"""Bad Apple!! ASCII art renderer.

Subscribes to ``/bad_apple/image`` and renders every incoming frame as
ASCII art directly in the terminal.  The renderer draws into a double-height
buffer and flips it to the screen with a single ANSI escape sequence, so the
output does not scroll and stays at a steady frame rate.

A ``std_srvs/Trigger`` service named ``/bad_apple/ascii_next`` advances the
rendering by one frame on demand, which is handy for stepping through the
animation while debugging.
"""

import shutil
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from .common import ASCII_RAMP, image_to_ascii

# ANSI helpers.
CSI = '\x1b['
HIDE_CURSOR = CSI + '?25l'
SHOW_CURSOR = CSI + '?25h'
CLEAR_SCREEN = CSI + '2J'
CURSOR_HOME = CSI + 'H'


def terminal_size(default=(100, 40)):
    """Return (columns, rows) of the terminal, with a sane fallback."""
    try:
        size = shutil.get_terminal_size((default[0], default[1]))
        return size.columns, size.lines
    except Exception:
        return default


class BadAppleAscii(Node):
    """Renders the Bad Apple!! image stream as terminal ASCII art."""

    def __init__(self):
        super().__init__('bad_apple_ascii')

        self.declare_parameter('width', 100)
        self.declare_parameter('auto_fit', True)
        self.declare_parameter('invert', False)
        self.declare_parameter('ramp', ASCII_RAMP)
        self.declare_parameter('fps_limit', 30.0)

        self.width = int(self.get_parameter('width').value)
        self.auto_fit = bool(self.get_parameter('auto_fit').value)
        self.invert = bool(self.get_parameter('invert').value)
        self.ramp = self.get_parameter('ramp').value
        self.fps_limit = float(self.get_parameter('fps_limit').value)

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.create_subscription(Image, '/bad_apple/image', self._on_image, qos)
        self.create_service(Trigger, '/bad_apple/ascii_next', self._on_next)

        self._latest = None
        self._last_draw = 0.0
        self._min_interval = 1.0 / self.fps_limit if self.fps_limit > 0 else 0.0
        self._step_requested = False
        self._running = True

    def _on_next(self, request, response):
        self._step_requested = True
        response.success = True
        response.message = 'step requested'
        return response

    def _on_image(self, msg):
        self._latest = msg

    def _decode(self, msg):
        """Decode an Image message into a grayscale numpy array."""
        import cv2

        encoding = msg.encoding
        data = np.frombuffer(msg.data, dtype=np.uint8)

        if encoding == 'mono8':
            return data.reshape(msg.height, msg.step)[:, :msg.width]
        if encoding in ('rgb8', 'bgr8'):
            channels = 3
            img = data.reshape(msg.height, msg.step)[:, :msg.width * channels]
            img = img.reshape(msg.height, msg.width, channels)
            if encoding == 'rgb8':
                img = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
            else:
                img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            return img
        if encoding in ('rgba8', 'bgra8'):
            channels = 4
            img = data.reshape(msg.height, msg.step)[:, :msg.width * channels]
            img = img.reshape(msg.height, msg.width, channels)
            if encoding == 'rgba8':
                img = cv2.cvtColor(img, cv2.COLOR_RGBA2GRAY)
            else:
                img = cv2.cvtColor(img, cv2.COLOR_BGRA2GRAY)
            return img
        if encoding == '16UC1':
            img = data.reshape(msg.height, msg.step // 2)[:, :msg.width]
            return (img // 256).astype(np.uint8)
        return None

    def _render(self):
        """Render the latest frame; returns True if something was drawn."""
        if self._latest is None:
            return False

        now = time.monotonic()
        if not self._step_requested:
            if self._min_interval > 0 and (now - self._last_draw) < self._min_interval:
                return False
        self._step_requested = False
        self._last_draw = now

        gray = self._decode(self._latest)
        if gray is None:
            return False

        width = self.width
        if self.auto_fit:
            cols, rows = terminal_size()
            # Terminal cells are ~2x taller than wide; leave a couple of rows
            # for shell prompts and status output.
            max_rows = max(4, rows - 3)
            # image_to_ascii() renders `width * height / width_src * 0.5` rows,
            # so the largest width that still fits is:
            #     max_rows / (aspect * 0.5)
            aspect = gray.shape[0] / float(gray.shape[1])
            rows_per_col = max(aspect * 0.5, 1e-6)
            fitted = int(max_rows / rows_per_col)
            width = max(20, min(width, cols - 1, fitted))

        lines = image_to_ascii(
            gray,
            width=width,
            invert=self.invert,
            ramp=self.ramp,
        )
        if not lines:
            return False

        out = sys.stdout
        out.write(CLEAR_SCREEN + CURSOR_HOME)
        out.write('\n'.join(lines))
        out.write('\n')
        out.flush()
        return True

    def run(self):
        """Main loop: draw frames as they arrive."""
        sys.stdout.write(HIDE_CURSOR)
        sys.stdout.flush()
        try:
            while rclpy.ok() and self._running:
                # Spin briefly so the subscription callback can fill _latest.
                rclpy.spin_once(self, timeout_sec=0.005)
                self._render()
        except KeyboardInterrupt:
            pass
        except Exception:
            # The context may already be torn down (e.g. on SIGTERM); that is
            # a normal shutdown path for this node.
            if rclpy.ok():
                raise
        finally:
            try:
                sys.stdout.write(SHOW_CURSOR + CLEAR_SCREEN + CURSOR_HOME)
                sys.stdout.flush()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BadAppleAscii()
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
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
