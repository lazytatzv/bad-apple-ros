"""Integration check: the publisher really emits images and the ASCII
renderer really turns them into art.

Run inside the container:

    ros2 run bad_apple_ros bad_apple_node &
    python3 -m bad_apple_ros.integration_check
"""

import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from .common import image_to_ascii


class IntegrationCheck(Node):
    """Subscribes to the image topic and verifies that frames arrive."""

    def __init__(self):
        super().__init__('bad_apple_integration_check')
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.create_subscription(Image, '/bad_apple/image', self._on_image, qos)
        self.create_client(Trigger, '/bad_apple/start')
        self.frames = []
        self.encodings = set()

    def _on_image(self, msg):
        self.frames.append(msg)
        self.encodings.add(msg.encoding)


def main(args=None):
    rclpy.init(args=args)
    node = IntegrationCheck()
    failures = []

    try:
        # Give the publisher time to come up.
        deadline = time.time() + 20.0
        while time.time() < deadline and not node.frames:
            rclpy.spin_once(node, timeout_sec=0.1)

        if not node.frames:
            failures.append('no images received on /bad_apple/image')
        else:
            msg = node.frames[0]
            print(f'received {len(node.frames)} frames')
            print(f'encoding: {msg.encoding}  size: {msg.width}x{msg.height}')

            if msg.encoding != 'mono8':
                failures.append(f'unexpected encoding {msg.encoding}')

            data = np.frombuffer(msg.data, dtype=np.uint8)
            expected = msg.height * msg.width
            if data.size < expected:
                failures.append(
                    f'short payload: {data.size} < {expected}')

            gray = data.reshape(msg.height, msg.step)[:, :msg.width]
            if gray.max() == gray.min():
                failures.append('frame has no contrast')

            lines = image_to_ascii(gray, width=60)
            if not lines:
                failures.append('ASCII conversion produced nothing')
            else:
                print(f'ASCII art: {len(lines)} lines x {len(lines[0])} cols')
                for line in lines[:6]:
                    print('  ' + line)

        # The service must answer.
        client = node.create_client(Trigger, '/bad_apple/start')
        if client.wait_for_service(timeout_sec=5.0):
            req = Trigger.Request()
            future = client.call_async(req)
            deadline = time.time() + 5.0
            while not future.done() and time.time() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            if future.done() and future.result().success:
                print('service /bad_apple/start responded')
            else:
                failures.append('/bad_apple/start did not succeed')
        else:
            failures.append('/bad_apple/start service unavailable')
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if failures:
        print('FAILED:')
        for failure in failures:
            print(f'  - {failure}')
        return 1

    print('OK')
    return 0


if __name__ == '__main__':
    sys.exit(main())
