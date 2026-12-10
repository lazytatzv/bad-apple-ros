"""Bad Apple!! audio player.

Plays the Bad Apple!! theme in sync with the video published by
``bad_apple_node``.

It watches ``/bad_apple/playing`` and starts/stops the audio playback to
match.

Two playback modes are supported:

``bridge_url`` (recommended)
    The node only sends ``play`` / ``stop`` commands to a small HTTP server
    that runs on the *host* (``scripts/host_audio.py``).  The sound is then
    produced by the host's own audio stack (PipeWire / PulseAudio), which
    gives the best possible quality and keeps the container completely out
    of the audio device business.  The container uses ``network_mode: host``,
    so ``http://127.0.0.1:8765`` reaches the host.

local player (fallback)
    Without a bridge the node spawns a player inside the container.  Use
    ``ffmpeg -f pulse`` (output side) instead of ``ffplay``: ``ffplay`` has
    no option to select the audio output device, so it always opens the raw
    ALSA hardware.  When the host runs PipeWire, the container would then
    drive the sound card directly *while* PipeWire is driving it too: two
    different clocks (44100 Hz vs 48000 Hz) fight over the same device and
    the result is distorted / warbling audio.

    ros2 run bad_apple_ros bad_apple_audio --ros-args -p audio_path:=/path/to/wav
"""

import ctypes
import os
import shutil
import signal
import socket
import subprocess
import tempfile
import threading
import urllib.error
import urllib.request

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

AUDIO_URL = (
    'https://raw.githubusercontent.com/ShinniUwU/BadAppleKT/main/'
    'src/main/kotlin/bad_apple.wav'
)

# Default command line arguments per player.  ``extra_args`` overrides them.
PLAYER_DEFAULT_ARGS = {
    'ffmpeg': '-hide_banner -nostats -loglevel error',
    'ffplay': '-nodisp -autoexit -loglevel quiet',
}

# The host's PipeWire/PipeWire-pulse server runs at 48 kHz.  Resampling the
# 44.1 kHz source with soxr keeps the audio clean.
DEFAULT_SAMPLE_RATE = 48000

_PR_SET_PDEATHSIG = 1


def _child_setup():
    """Make the player die together with this node.

    The player is started in its own session so that a stray ``Ctrl-C`` in
    the terminal does not kill it halfway, and ``PR_SET_PDEATHSIG`` makes
    the kernel terminate it if this node dies unexpectedly (otherwise a
    muted player would keep running in the background).
    """
    try:
        os.setsid()
    except OSError:
        pass
    try:
        libc = ctypes.CDLL('libc.so.6', use_errno=True)
        libc.prctl(_PR_SET_PDEATHSIG, signal.SIGKILL, 0, 0, 0)
    except Exception:
        pass


def find_audio_file():
    """Locate a local audio file, preferring a cached download."""
    candidates = []
    env = os.environ.get('BAD_APPLE_AUDIO')
    if env:
        candidates.append(env)

    home = os.path.expanduser('~')
    candidates += [
        os.path.join(home, '.cache', 'bad_apple_ros', 'bad_apple.wav'),
        os.path.join(home, '.cache', 'bad_apple_ros', 'bad_apple.mp3'),
    ]

    for path in candidates:
        if path and os.path.exists(path):
            return path
    return ''


def pulse_socket_path():
    """Return the path of the PulseAudio/PipeWire socket, if any."""
    server = os.environ.get('PULSE_SERVER')
    if server:
        if server.startswith('unix:'):
            return server[len('unix:'):]
        # TCP based servers are not reachable from the container setup.
        return ''
    try:
        uid = os.getuid()
    except AttributeError:  # pragma: no cover - non POSIX
        return ''
    return f'/run/user/{uid}/pulse/native'


def pulse_available():
    """Return True when the host's PulseAudio socket can be connected to."""
    path = pulse_socket_path()
    if not path or not path.startswith('/'):
        return False
    if not os.path.exists(path):
        return False
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        sock.settimeout(1.0)
        sock.connect(path)
        return True
    except OSError:
        return False
    finally:
        sock.close()


class BadAppleAudio(Node):
    """Plays the Bad Apple!! theme alongside the published video."""

    def __init__(self):
        super().__init__('bad_apple_audio')

        self.declare_parameter('audio_path', find_audio_file())
        self.declare_parameter('bridge_url', '')
        self.declare_parameter('player', 'ffmpeg')
        self.declare_parameter('extra_args', '')
        self.declare_parameter('output', 'auto')
        self.declare_parameter('autoplay', True)
        self.declare_parameter('volume', 100)
        self.declare_parameter('sample_rate', DEFAULT_SAMPLE_RATE)
        self.declare_parameter('resample', True)

        self.audio_path = self.get_parameter('audio_path').value
        self.bridge_url = str(self.get_parameter('bridge_url').value or '').strip()
        self.player = self.get_parameter('player').value
        self.extra_args = self.get_parameter('extra_args').value
        self.autoplay = bool(self.get_parameter('autoplay').value)

        self._proc = None
        self._stderr_file = None
        self._playing = False
        self._stopping = False

        self.create_subscription(Bool, '/bad_apple/playing', self._on_playing, 10)
        self.create_service(Trigger, '/bad_apple/audio_start', self._on_start)
        self.create_service(Trigger, '/bad_apple/audio_stop', self._on_stop)

        if self.bridge_url:
            self.get_logger().info(
                f'using the host audio bridge at {self.bridge_url}'
            )
        elif not self.audio_path:
            self.get_logger().warn(
                'no audio file found. Download one and pass '
                '-p audio_path:=<file>, or set BAD_APPLE_AUDIO.'
            )
        elif not shutil.which(self.player):
            self.get_logger().warn(
                f'player {self.player!r} not found in PATH; audio disabled. '
                'Install it with: apt-get install -y ffmpeg'
            )

    def _on_playing(self, msg):
        if msg.data and not self._playing:
            self._playing = True
            if self.autoplay:
                self.play()
        elif not msg.data and self._playing:
            self._playing = False
            self.stop()

    def _on_start(self, request, response):
        ok = self.play()
        response.success = ok
        response.message = 'playing audio' if ok else 'could not start audio'
        return response

    def _on_stop(self, request, response):
        self.stop()
        response.success = True
        response.message = 'audio stopped'
        return response

    def _output_mode(self):
        """Return 'pulse' or 'alsa' for the given ``output`` parameter."""
        requested = str(self.get_parameter('output').value).lower()
        if requested in ('pulse', 'alsa'):
            return requested
        # auto: prefer the host's audio server, fall back to raw ALSA.
        if pulse_available():
            return 'pulse'
        return 'alsa'

    def _build_command(self, executable, mode):
        """Build the player command line."""
        player = os.path.basename(executable)
        extra = self.extra_args.split()
        if not extra:
            extra = PLAYER_DEFAULT_ARGS.get(player, '').split()

        volume = float(self.get_parameter('volume').value)

        if player == 'ffmpeg':
            args = [executable] + extra + ['-i', self.audio_path]

            filters = []
            if bool(self.get_parameter('resample').value):
                rate = int(self.get_parameter('sample_rate').value)
                filters.append(f'aresample=resampler=soxr:osr={rate}')
            # ffplay's -volume 100 means "unity gain"; map it to the same.
            filters.append(f'volume={volume / 100.0:.6f}')
            args += ['-af', ','.join(filters)]

            if mode == 'pulse':
                args += ['-f', 'pulse', '/dev/null']
            else:
                args += ['-f', 'alsa', 'default']
            return args

        # ffplay and friends.
        args = [executable] + extra + ['-volume', str(int(volume)), self.audio_path]
        return args

    def _bridge_request(self, command):
        """Send a play/stop command to the host side audio bridge."""
        url = f'{self.bridge_url.rstrip("/")}/{command}'
        try:
            with urllib.request.urlopen(url, data=b'', timeout=5.0) as response:
                body = response.read().decode('utf-8', 'replace')
        except (urllib.error.URLError, OSError, ValueError) as exc:
            self.get_logger().error(f'audio bridge request failed: {exc}')
            return False
        self.get_logger().info(f'audio bridge: {command} -> {body.strip()}')
        return True

    def play(self):
        """Start audio playback.  Returns True if the player was launched."""
        if self.bridge_url:
            return self._bridge_request('play')
        if not self.audio_path:
            self.get_logger().error('audio_path is not set')
            return False
        if self._proc is not None and self._proc.poll() is None:
            return True

        executable = shutil.which(self.player)
        if executable is None:
            self.get_logger().error(f'player {self.player!r} not found')
            return False

        mode = self._output_mode()
        args = self._build_command(executable, mode)

        self.get_logger().info(f'starting audio ({mode}): {" ".join(args)}')

        try:
            err_file = tempfile.TemporaryFile(mode='w+b')
        except OSError:
            err_file = None
        self._stderr_file = err_file

        try:
            self._proc = subprocess.Popen(
                args,
                stdout=subprocess.DEVNULL,
                stderr=err_file if err_file is not None else subprocess.DEVNULL,
                preexec_fn=_child_setup,
            )
        except OSError as exc:
            self.get_logger().error(f'failed to start player: {exc}')
            self._proc = None
            self._close_stderr()
            return False

        self._stopping = False
        threading.Thread(target=self._watch, daemon=True).start()
        return True

    def _watch(self):
        """Wait for the player to exit and report failures."""
        proc = self._proc
        if proc is None:
            return
        code = proc.wait()
        if code != 0 and not self._stopping:
            message = self._read_stderr()
            self.get_logger().error(
                f'player exited with code {code}'
                + (f': {message}' if message else '')
            )

    def _read_stderr(self):
        if self._stderr_file is None:
            return ''
        try:
            self._stderr_file.seek(0)
            data = self._stderr_file.read().decode('utf-8', 'replace').strip()
        except (OSError, ValueError):
            return ''
        return data[-500:]

    def _close_stderr(self):
        if self._stderr_file is not None:
            try:
                self._stderr_file.close()
            except OSError:
                pass
            self._stderr_file = None

    def _signal_player(self, proc, sig):
        """Send a signal to the player (and its group, if it has one)."""
        try:
            pgid = os.getpgid(proc.pid)
        except OSError:
            pgid = None
        if pgid is not None and pgid == proc.pid:
            # The child called setsid(), so it leads its own group.
            try:
                os.killpg(pgid, sig)
                return
            except OSError:
                pass
        try:
            proc.send_signal(sig)
        except OSError:
            pass

    def stop(self):
        """Stop audio playback."""
        if self.bridge_url:
            self._bridge_request('stop')
            return
        if self._proc is None:
            return
        self._stopping = True
        proc = self._proc
        if proc.poll() is None:
            self._signal_player(proc, signal.SIGTERM)
            try:
                proc.wait(timeout=1.5)
            except subprocess.TimeoutExpired:
                # ffmpeg only reacts to SIGTERM between write chunks, so make
                # sure it really goes away.
                self._signal_player(proc, signal.SIGKILL)
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    pass
        self._proc = None
        self._close_stderr()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BadAppleAudio()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        # The context may already be torn down (e.g. on SIGTERM); that is a
        # normal shutdown path for this node.
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            try:
                node.stop()
                node.destroy_node()
            except Exception:
                pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
