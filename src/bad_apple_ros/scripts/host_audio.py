#!/usr/bin/env python3
"""Host side audio bridge for the Bad Apple!! ROS 2 demo.

The ROS nodes live inside a Docker container, but the sound card belongs to
the host (which usually runs PipeWire / PulseWire).  Playing the audio
inside the container means fighting with the host's audio server for the
device, which sounds bad.

This tiny HTTP server runs on the *host* and plays the audio with whatever
player is available (ffplay, paplay, pw-play, ...).  The container talks to
it through `http://127.0.0.1:<port>/play` and `.../stop` (the container uses
`network_mode: host`, so 127.0.0.1 is the host's loopback).

    python3 host_audio.py [--audio FILE] [--port PORT]

Only the Python standard library is required.
"""

import argparse
import ctypes
import http.server
import json
import os
import shutil
import signal
import subprocess
import sys
import threading
import time

DEFAULT_AUDIO = os.path.join(
    os.path.expanduser('~'), '.cache', 'bad_apple_ros', 'bad_apple.wav'
)
DEFAULT_PID_FILE = os.path.join(
    os.path.expanduser('~'), '.cache', 'bad_apple_ros', 'host_audio.pid'
)

_PR_SET_PDEATHSIG = 1


def die_with_parent():
    """Ask the kernel to kill this process when its parent goes away."""
    try:
        libc = ctypes.CDLL('libc.so.6', use_errno=True)
        libc.prctl(_PR_SET_PDEATHSIG, signal.SIGKILL, 0, 0, 0)
    except Exception:
        pass


# Spawning helper: it sets PR_SET_PDEATHSIG and then execs the real player,
# so the player dies automatically when the bridge dies (the bridge itself
# is killed with SIGKILL when its parent goes away, which would otherwise
# leave an orphaned player behind).
PLAYER_WRAPPER = (
    'import ctypes, os, sys;'
    'ctypes.CDLL("libc.so.6").prctl(1, 9, 0, 0, 0);'
    'os.execvp(sys.argv[1], sys.argv[1:])'
)

# Players in the order they are tried.  The first one that exists is used.
PLAYERS = (
    ['ffplay', '-nodisp', '-autoexit', '-loglevel', 'quiet'],
    ['paplay'],
    ['pw-play'],
    ['mpv', '--no-video', '--really-quiet'],
)


def find_player():
    """Return (command list, executable) of the first available player."""
    for command in PLAYERS:
        executable = shutil.which(command[0])
        if executable:
            return [executable] + command[1:], executable
    return None, None


class AudioBridge:
    """Keeps track of the playback process."""

    def __init__(self, audio_path):
        self.audio_path = audio_path
        self._lock = threading.Lock()
        self._proc = None
        self._command, self._executable = find_player()

    @property
    def available(self):
        return self._command is not None

    def describe(self):
        if not self.available:
            return 'no audio player found (install ffplay / pulseaudio-utils)'
        return f'{self._executable} ({self.audio_path})'

    def play(self):
        with self._lock:
            if not self.available:
                return 'no player available'
            if self._proc is not None and self._proc.poll() is None:
                return 'already playing'
            if not os.path.exists(self.audio_path):
                return f'audio file not found: {self.audio_path}'
            try:
                self._proc = subprocess.Popen(
                    [sys.executable, '-c', PLAYER_WRAPPER]
                    + self._command + [self.audio_path],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    start_new_session=True,
                )
            except OSError as exc:
                self._proc = None
                return f'failed to start player: {exc}'
            return 'playing'

    def stop(self):
        with self._lock:
            proc = self._proc
            self._proc = None
            if proc is None or proc.poll() is not None:
                return 'not playing'
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except OSError:
                proc.terminate()
            try:
                proc.wait(timeout=1.5)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except OSError:
                    proc.kill()
            return 'stopped'


def make_handler(bridge):
    class Handler(http.server.BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def _reply(self, message):
            body = json.dumps({'message': message}).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path.rstrip('/') in ('', '/ping'):
                self._reply('pong')
            elif self.path.rstrip('/') == '/status':
                self._reply(bridge.describe())
            else:
                self._reply('unknown command')

        def do_POST(self):
            command = self.path.rstrip('/')
            if command == '/play':
                self._reply(bridge.play())
            elif command == '/stop':
                self._reply(bridge.stop())
            else:
                self._reply('unknown command')

        def log_message(self, *args):
            pass

    return Handler


def kill_stale_instance(pid_file):
    """Stop a bridge that is still running from an earlier session."""
    try:
        with open(pid_file, encoding='utf-8') as handle:
            pid = int(handle.read().strip())
    except (OSError, ValueError):
        return
    try:
        os.kill(pid, signal.SIGTERM)
    except OSError:
        return
    for _ in range(20):
        try:
            os.kill(pid, 0)
        except OSError:
            break
        time.sleep(0.1)
    else:
        try:
            os.kill(pid, signal.SIGKILL)
        except OSError:
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--audio', default=DEFAULT_AUDIO,
                        help='audio file to play')
    parser.add_argument('--port', type=int, default=8765,
                        help='TCP port to listen on')
    parser.add_argument('--pid-file', default=DEFAULT_PID_FILE,
                        help='file that stores the pid of this bridge')
    args = parser.parse_args()

    die_with_parent()
    bridge = AudioBridge(args.audio)

    try:
        server = http.server.ThreadingHTTPServer(
            ('127.0.0.1', args.port), make_handler(bridge)
        )
    except OSError as exc:
        print(f'error: cannot listen on port {args.port}: {exc}',
              file=sys.stderr)
        return 1
    server.daemon_threads = True

    def shutdown(*_):
        bridge.stop()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)

    try:
        os.makedirs(os.path.dirname(args.pid_file), exist_ok=True)
        kill_stale_instance(args.pid_file)
        with open(args.pid_file, 'w', encoding='utf-8') as handle:
            handle.write(str(os.getpid()))
    except OSError:
        pass

    print(f'host audio bridge listening on http://127.0.0.1:{args.port}')
    print(f'player: {bridge.describe()}')
    sys.stdout.flush()

    try:
        server.serve_forever()
    finally:
        bridge.stop()
        try:
            os.remove(args.pid_file)
        except OSError:
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
