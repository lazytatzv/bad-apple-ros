"""Bad Apple!! audio player.

Plays the Bad Apple!! theme in sync with the video published by
``bad_apple_node``.

It watches ``/bad_apple/playing`` and starts/stops the audio process to
match.  The player is spawned as a child process so that stopping playback
is immediate.

The node is designed to run inside the ROS 2 container.  The container needs
``ffplay`` (from ffmpeg) and access to a sound device, either through
``/dev/snd`` or through the host's PulseAudio/PipeWire socket.

    ros2 run bad_apple_ros bad_apple_audio --ros-args -p audio_path:=/path/to/wav
"""

import os
import shutil
import subprocess

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

AUDIO_URL = (
    'https://raw.githubusercontent.com/ShinniUwU/BadAppleKT/main/'
    'src/main/kotlin/bad_apple.wav'
)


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


class BadAppleAudio(Node):
    """Plays the Bad Apple!! theme alongside the published video."""

    def __init__(self):
        super().__init__('bad_apple_audio')

        self.declare_parameter('audio_path', find_audio_file())
        self.declare_parameter('player', 'ffplay')
        self.declare_parameter('extra_args', '-nodisp -autoexit -loglevel quiet')
        self.declare_parameter('autoplay', True)
        self.declare_parameter('volume', 100)

        self.audio_path = self.get_parameter('audio_path').value
        self.player = self.get_parameter('player').value
        self.extra_args = self.get_parameter('extra_args').value
        self.autoplay = bool(self.get_parameter('autoplay').value)

        self._proc = None
        self._playing = False

        self.create_subscription(Bool, '/bad_apple/playing', self._on_playing, 10)
        self.create_service(Trigger, '/bad_apple/audio_start', self._on_start)
        self.create_service(Trigger, '/bad_apple/audio_stop', self._on_stop)

        if not self.audio_path:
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

    def play(self):
        """Start audio playback.  Returns True if the player was launched."""
        if not self.audio_path:
            self.get_logger().error('audio_path is not set')
            return False
        if self._proc is not None and self._proc.poll() is None:
            return True

        executable = shutil.which(self.player)
        if executable is None:
            self.get_logger().error(f'player {self.player!r} not found')
            return False

        args = [executable]
        args += self.extra_args.split()
        args += ['-volume', str(self.get_parameter('volume').value)]
        args += [self.audio_path]

        self.get_logger().info(f'starting audio: {" ".join(args)}')
        try:
            self._proc = subprocess.Popen(
                args,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        except OSError as exc:
            self.get_logger().error(f'failed to start player: {exc}')
            self._proc = None
            return False
        return True

    def stop(self):
        """Stop audio playback."""
        if self._proc is None:
            return
        if self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self._proc.kill()
        self._proc = None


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
