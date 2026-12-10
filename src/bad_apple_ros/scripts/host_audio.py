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
import http.server
import json
import os
import shutil
import signal
import subprocess
import sys
import threading

DEFAULT_AUDIO = os.path.join(
    os.path.expanduser('~'), '.cache', 'bad_apple_ros', 'bad_apple.wav'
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
                    self._command + [self.audio_path],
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--audio', default=DEFAULT_AUDIO,
                        help='audio file to play')
    parser.add_argument('--port', type=int, default=8765,
                        help='TCP port to listen on')
    args = parser.parse_args()

    bridge = AudioBridge(args.audio)
    server = http.server.ThreadingHTTPServer(
        ('127.0.0.1', args.port), make_handler(bridge)
    )
    server.daemon_threads = True

    def shutdown(*_):
        bridge.stop()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)

    print(f'host audio bridge listening on http://127.0.0.1:{args.port}')
    print(f'player: {bridge.describe()}')
    sys.stdout.flush()

    try:
        server.serve_forever()
    finally:
        bridge.stop()


if __name__ == '__main__':
    main()
