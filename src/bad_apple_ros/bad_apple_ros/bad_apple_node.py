"""Bad Apple!! video publisher.

Decodes the Bad Apple!! music video and publishes each frame as a
``sensor_msgs/Image`` on ``/bad_apple/image``.  Playback is driven by a timer
so the publish rate stays decoupled from the decoder speed, and a
``std_msgs/Bool`` "playing" flag plus a ``std_srvs/Trigger`` service give
other nodes a reliable start signal (the ASCII viewer and the host-side
audio player both key off it).
"""

import os
import threading

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Empty, Float64
from std_srvs.srv import Trigger

from .common import default_media_path, probe_video, to_gray_message


class BadAppleNode(Node):
    """Publishes Bad Apple!! frames as grayscale images."""

    def __init__(self):
        super().__init__('bad_apple')

        self.declare_parameter('media_path', default_media_path())
        self.declare_parameter('publish_rate', 30.0)
        self.declare_parameter('loop', True)
        self.declare_parameter('autoplay', True)
        self.declare_parameter('frame_id', 'bad_apple')
        self.declare_parameter('publish_color', False)
        # Sheet-sync support: the drawing arms request a frame a few seconds
        # in the future (/bad_apple/frame_request, continuous video seconds)
        # and time their stroke so it completes exactly when that frame is
        # displayed.  When a sheet is finished (/bad_apple/sheet_done) the
        # video pauses for ``end_hold`` seconds so the perfect match between
        # the ink and the background can be seen.  Normal playback is never
        # slowed down otherwise.
        self.declare_parameter('end_hold', 2.5)

        self.media_path = self.get_parameter('media_path').value
        if not self.media_path:
            self.media_path = default_media_path()
        self.publish_rate = max(1.0, float(self.get_parameter('publish_rate').value))
        self.loop = bool(self.get_parameter('loop').value)
        self.autoplay = bool(self.get_parameter('autoplay').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.publish_color = bool(self.get_parameter('publish_color').value)
        self.end_hold = max(0.0, float(self.get_parameter('end_hold').value))

        if not self.media_path or not os.path.exists(self.media_path):
            self.get_logger().error(
                f'media file not found: {self.media_path!r}. '
                'Set the "media_path" parameter.'
            )
            raise FileNotFoundError(self.media_path)

        self.fps, self.frame_count, width, height = probe_video(self.media_path)
        self.get_logger().info(
            f'loaded {self.media_path} '
            f'({width}x{height}, {self.fps:.2f} fps, {self.frame_count} frames)'
        )

        # Reliable delivery: the ASCII viewer must not miss frames.
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE

        self.image_pub = self.create_publisher(Image, '/bad_apple/image', qos)
        self.playing_pub = self.create_publisher(Bool, '/bad_apple/playing', 10)
        self.video_time_pub = self.create_publisher(
            Float64, '/bad_apple/video_time', 10)
        self.preview_pub = self.create_publisher(
            Image, '/bad_apple/preview_image', qos)
        self.create_subscription(
            Float64, '/bad_apple/frame_request', self._on_frame_request, 10)
        self.create_subscription(
            Empty, '/bad_apple/sheet_done', self._on_sheet_done, 10)
        self.create_service(Trigger, '/bad_apple/start', self._on_start)
        self.create_service(Trigger, '/bad_apple/stop', self._on_stop)

        self._lock = threading.Lock()
        self._cap = cv2.VideoCapture(self.media_path)
        self._frame_index = 0
        self._playing = False
        self._loops = 0
        self._hold_until = None
        # Independent decoder for future-frame previews, so that seeking for
        # the drawing arms never disturbs normal playback.
        self._preview_cap = cv2.VideoCapture(self.media_path)

        self.timer = self.create_timer(1.0 / self.publish_rate, self._tick)

        # Announce the current state once, so that a late-joining subscriber
        # (the audio player, for instance) learns whether we are playing.
        self._announce_timer = self.create_timer(0.5, self._announce)

        if self.autoplay:
            # Start a moment later so that subscribers have time to match.
            self._autoplay_timer = self.create_timer(1.5, self._autoplay_start)
            self.get_logger().info('autoplay enabled; starting shortly')
        else:
            self._autoplay_timer = None

    # -- service callbacks ------------------------------------------------
    def _on_start(self, request, response):
        self.start()
        self.playing_pub.publish(Bool(data=True))
        response.success = True
        response.message = 'playing'
        return response

    def _on_stop(self, request, response):
        self.stop()
        self.playing_pub.publish(Bool(data=False))
        response.success = True
        response.message = 'stopped'
        return response

    def _announce(self):
        """Publish the playing flag once at startup so late joiners sync up."""
        self.playing_pub.publish(Bool(data=self._playing))
        self._announce_timer.cancel()

    def _autoplay_start(self):
        """Kick off playback shortly after the node comes up."""
        self._autoplay_timer.cancel()
        self.start()
        # Re-announce now that we are playing, so late joiners catch up.
        self.playing_pub.publish(Bool(data=True))

    def start(self):
        """Begin (or resume) playback."""
        with self._lock:
            self._playing = True
            if self.frame_count > 0 and self._frame_index >= self.frame_count:
                self._cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                self._frame_index = 0
                self._loops = 0
        self.get_logger().info('playback started')

    def stop(self):
        """Pause playback."""
        with self._lock:
            self._playing = False
        self.get_logger().info('playback stopped')

    # -- drawing sync -----------------------------------------------------
    def _on_sheet_done(self, _msg):
        """A sheet was finished: hold the matching frame for a moment."""
        now_s = self.get_clock().now().nanoseconds * 1e-9
        with self._lock:
            self._hold_until = now_s + self.end_hold

    def _on_frame_request(self, msg):
        """Serve a future frame without disturbing normal playback.

        ``msg.data`` is continuous video time in seconds (loops included).
        """
        if self.frame_count <= 0 or self.fps <= 0:
            return
        index = int(msg.data * self.fps) % self.frame_count
        with self._lock:
            self._preview_cap.set(cv2.CAP_PROP_POS_FRAMES, index)
            ok, frame = self._preview_cap.read()
        if not ok:
            return
        gray = to_gray_message(frame)
        msg = Image()
        msg.height = gray.shape[0]
        msg.width = gray.shape[1]
        msg.encoding = 'mono8'
        msg.is_bigendian = 0
        msg.step = gray.shape[1]
        msg.data = gray.tobytes()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.preview_pub.publish(msg)

    # -- main loop --------------------------------------------------------
    def _tick(self):
        with self._lock:
            if not self._playing:
                return
            now_s = self.get_clock().now().nanoseconds * 1e-9
            if self._hold_until is not None:
                if now_s < self._hold_until:
                    return
                self._hold_until = None

            ok, frame = self._cap.read()
            if not ok:
                if self.loop and self.frame_count > 0:
                    self._cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    self._frame_index = 0
                    self._loops += 1
                    ok, frame = self._cap.read()
                    if not ok:
                        self._playing = False
                        self.playing_pub.publish(Bool(data=False))
                        return
                else:
                    self._playing = False
                    self.playing_pub.publish(Bool(data=False))
                    self.get_logger().info('playback finished')
                    return

            self._frame_index += 1
            # Continuous timestamp of the frame being displayed right now.
            video_time = (self._loops * self.frame_count
                          + self._frame_index - 1) / self.fps

        gray = to_gray_message(frame)

        if self.publish_color:
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            msg = Image()
            msg.height = rgb.shape[0]
            msg.width = rgb.shape[1]
            msg.encoding = 'rgb8'
            msg.is_bigendian = 0
            msg.step = rgb.shape[1] * 3
            msg.data = rgb.tobytes()
        else:
            msg = Image()
            msg.height = gray.shape[0]
            msg.width = gray.shape[1]
            msg.encoding = 'mono8'
            msg.is_bigendian = 0
            msg.step = gray.shape[1]
            msg.data = gray.tobytes()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.image_pub.publish(msg)
        self.video_time_pub.publish(Float64(data=float(video_time)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BadAppleNode()
        rclpy.spin(node)
    except FileNotFoundError:
        pass
    except KeyboardInterrupt:
        pass
    except Exception:
        # The ROS context can already be torn down when launch stops the
        # process (SIGINT / SIGTERM); that is a normal shutdown, not an error.
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
