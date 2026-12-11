"""Bad Apple!! control telemetry dashboard.

A live dashboard for the drawing arm.  It aggregates the telemetry stream of
the controller with live information taken from the ROS 2 graph (node count,
topic count, publish rate, TF availability) and renders it in place in the
terminal, so the video shows a real control room view instead of a picture.

The upper part of the screen is a live plot of the drawing workspace: the
planned path, the ink the arm has already drawn, the commanded target and
the real tool position.
"""

import json
import os
import shutil
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

RESET = '\x1b[0m'
BOLD = '\x1b[1m'
DIM = '\x1b[2m'
CYAN = '\x1b[36m'
GREEN = '\x1b[32m'
YELLOW = '\x1b[33m'
RED = '\x1b[31m'
MAGENTA = '\x1b[35m'

SPARK = '▁▂▃▄▅▆▇█'


def bar(value, maximum, width=10):
    """Return a small ASCII bar for ``value`` in ``[0, maximum]``."""
    if maximum <= 0:
        return ' ' * width
    ratio = max(0.0, min(1.0, value / maximum))
    filled = int(round(ratio * width))
    return '#' * filled + '.' * (width - filled)


def sparkline(values, width=40):
    """Render a list of numbers as a unicode sparkline."""
    if not values:
        return ''
    data = list(values)[-width:]
    low = min(data)
    high = max(data)
    span = high - low
    out = []
    for value in data:
        if span <= 1e-12:
            out.append(SPARK[0])
        else:
            index = int((value - low) / span * (len(SPARK) - 1))
            out.append(SPARK[max(0, min(len(SPARK) - 1, index))])
    return ''.join(out)


class WorkspaceCanvas:
    """A tiny ASCII plot of the drawing workspace."""

    def __init__(self, width=45, height=18):
        self.width = width
        self.height = height
        self.grid = [[' '] * width for _ in range(height)]

    def clear(self):
        for row in self.grid:
            for index in range(len(row)):
                row[index] = ' '

    def plot(self, x, y, bounds, character, overwrite=True):
        """Plot a point in workspace coordinates."""
        if bounds is None:
            return
        x_min, y_min, x_max, y_max = bounds
        if x_max - x_min < 1e-9 or y_max - y_min < 1e-9:
            return
        column = int((x - x_min) / (x_max - x_min) * (self.width - 1))
        row = int((y_max - y) / (y_max - y_min) * (self.height - 1))
        column = max(0, min(self.width - 1, column))
        row = max(0, min(self.height - 1, row))
        if overwrite or self.grid[row][column] == ' ':
            self.grid[row][column] = character

    def polyline(self, points, bounds, character):
        for point in points or []:
            self.plot(point[0], point[1], bounds, character, overwrite=False)

    def frame(self, bounds):
        """Draw the border of the workspace."""
        if bounds is None:
            return
        x_min, y_min, x_max, y_max = bounds
        corners = [
            (x_min, y_min), (x_max, y_min), (x_min, y_max), (x_max, y_max)]
        for corner in corners:
            self.plot(corner[0], corner[1], bounds, '.')

    def text(self):
        return '\n'.join(''.join(row).rstrip() for row in self.grid)


class BadAppleDashboard(Node):
    """Renders the live control telemetry in the terminal."""

    def __init__(self):
        super().__init__('bad_apple_dashboard')

        self.declare_parameter('refresh_rate', 10.0)
        self.declare_parameter('history', 60)

        self.history_size = int(self.get_parameter('history').value)
        self.telemetry = {}
        self.errors = []
        self.image_count = 0
        self.image_rate = 0.0
        self._last_image_time = time.monotonic()
        self._drawn_lines = 0
        self._graph_cache = (0.0, 0, 0)
        self._tf_ok = False
        self.canvas = WorkspaceCanvas()

        self.telemetry_sub = self.create_subscription(
            String, '/bad_apple/arm/telemetry', self._on_telemetry, 10)
        self.image_sub = self.create_subscription(
            Image, '/bad_apple/image', self._on_image, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.timer = self.create_timer(
            1.0 / max(1.0, float(self.get_parameter('refresh_rate').value)),
            self._draw)

    # -- inputs ------------------------------------------------------------
    def _on_telemetry(self, msg):
        try:
            self.telemetry = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        error = self.telemetry.get('error_mm')
        if isinstance(error, (int, float)):
            self.errors.append(float(error))
            if len(self.errors) > self.history_size * 4:
                del self.errors[:len(self.errors) // 2]

    def _on_image(self, msg):
        self.image_count += 1

    # -- helpers -----------------------------------------------------------
    def _graph_info(self):
        """Return (node count, topic count), refreshed once per second."""
        now = time.monotonic()
        stamp, nodes, topics = self._graph_cache
        if now - stamp < 1.0:
            return nodes, topics
        try:
            nodes = len(self.get_node_names_and_namespaces())
            topics = len(self.get_topic_names_and_types())
        except Exception:
            nodes, topics = 0, 0
        self._graph_cache = (now, nodes, topics)
        return nodes, topics

    def _check_tf(self):
        """Check whether the arm's transform chain is available."""
        try:
            self.tf_buffer.lookup_transform(
                'base_link', 'tool_link', Time())
            return True
        except Exception:
            return False

    def _term_width(self):
        try:
            return max(72, shutil.get_terminal_size((100, 40)).columns)
        except Exception:
            return 100

    def _draw_canvas(self, telemetry):
        """Render the live plot of the drawing workspace."""
        bounds = telemetry.get('path_bounds')
        self.canvas.clear()
        if not bounds or len(bounds) != 4:
            return None
        self.canvas.frame(bounds)
        self.canvas.polyline(telemetry.get('path'), bounds, '.')
        self.canvas.polyline(telemetry.get('trail'), bounds, '#')
        desired = telemetry.get('desired')
        if desired:
            self.canvas.plot(desired[0], desired[1], bounds, '+')
        tool = telemetry.get('tool')
        if tool:
            self.canvas.plot(tool[0], tool[1], bounds, '@')
        return self.canvas.text()

    # -- rendering ---------------------------------------------------------
    def _draw(self):
        telemetry = self.telemetry
        width = self._term_width()

        # Image publish rate.
        now = time.monotonic()
        elapsed = now - self._last_image_time
        if elapsed >= 1.0:
            self.image_rate = self.image_count / elapsed
            self.image_count = 0
            self._last_image_time = now

        nodes, topics = self._graph_info()
        self._tf_ok = self._check_tf()

        progress = float(telemetry.get('progress', 0.0))
        stroke_time = float(telemetry.get('stroke_time', 0.0))
        machine_state = telemetry.get('machine_state')
        if machine_state is None:
            machine_state = 'DRAWING' if progress > 0.0 else 'IDLE'
        states = {
            'DRAWING': (GREEN, 'DRAWING'),
            'APPROACH': (CYAN, 'APPROACH'),
            'HOLD': (MAGENTA, 'HOLD'),
            'WAIT': (YELLOW, 'WAIT'),
            'IDLE': (YELLOW, 'IDLE'),
        }
        state_color, state_label = states.get(
            machine_state, (YELLOW, machine_state))
        pose_number = telemetry.get('pose', telemetry.get('lap', 1))

        lines = []
        lines.append(
            f'{BOLD}{CYAN}Bad Apple!! Draw Bot{RESET}  '
            f'{state_color}● {state_label}{RESET}  '
            f'{DIM}ROS 2 robot control telemetry{RESET}')
        lines.append(
            f'  progress {bar(progress, 1.0, 20)} {progress * 100:5.1f}%  '
            f' t {stroke_time:6.2f}s  pose {pose_number}')
        lines.append('')

        canvas = self._draw_canvas(telemetry)
        if canvas:
            lines.append(f'  {DIM}WORKSPACE{RESET} '
                         f'{DIM}(. path  # ink  + target  @ tool){RESET}')
            for row in canvas.splitlines():
                lines.append('  ' + row)
            lines.append('')

        joints = telemetry.get('joint_positions', [])
        velocities = telemetry.get('joint_velocities', [])
        names = telemetry.get('joint_names', ['q1', 'q2', 'q3'])
        if joints:
            lines.append(f'  {DIM}JOINTS{RESET}')
            for index, (name, value) in enumerate(zip(names, joints)):
                speed = velocities[index] if index < len(velocities) else 0.0
                lines.append(
                    f'    {name:<16}{value:+7.3f} rad   qdot {speed:+6.2f} rad/s')
            lines.append('')

        tool = telemetry.get('tool', [0.0, 0.0, 0.0])
        desired = telemetry.get('desired', [0.0, 0.0, 0.0])
        error_mm = float(telemetry.get('error_mm', 0.0))
        error_color = GREEN if error_mm < 5.0 else (
            YELLOW if error_mm < 20.0 else RED)
        lines.append(
            f'  {DIM}TOOL{RESET}  actual ({tool[0]:+.3f},{tool[1]:+.3f})  '
            f'desired ({desired[0]:+.3f},{desired[1]:+.3f})  '
            f'err {error_color}{error_mm:6.2f} mm{RESET}')

        trajectory = (
            f'  {DIM}PATH{RESET}    v {float(telemetry.get("command_speed", 0.0)):.3f} m/s'
            f'  v_max {float(telemetry.get("peak_speed", 0.0)):.3f} m/s'
            f'  s {float(telemetry.get("path_length", 0.0)):.3f} m'
            f'  pts {int(telemetry.get("path_points", 0))}')
        lines.append(trajectory)

        ik = telemetry.get('ik', {})
        limit_flag = (f'{RED}● limit{RESET}' if ik.get('limited')
                      else f'{GREEN}○{RESET}')
        lines.append(
            f'  {DIM}IK{RESET}      DLS damp {float(ik.get("damping", 0.0)):.3f}'
            f'  iter {int(ik.get("iterations", 0)):2d}'
            f'  pos {float(ik.get("position_residual_mm", 0.0)):6.2f} mm'
            f'  joints {limit_flag}')

        tracker = telemetry.get('tracker', {})
        position = tracker.get('position', [0.0, 0.0])
        velocity = tracker.get('velocity', [0.0, 0.0])
        lines.append(
            f'  {DIM}KF{RESET}       pos ({position[0]:.3f},{position[1]:.3f})'
            f'  vel ({velocity[0]:+.3f},{velocity[1]:+.3f})'
            f'  sigma {float(tracker.get("sigma_mm", 0.0)):.1f} mm')

        domain = os.environ.get('ROS_DOMAIN_ID', '?')
        tf_text = (f'{GREEN}tf OK{RESET}' if self._tf_ok
                   else f'{YELLOW}tf n/a{RESET}')
        lines.append(
            f'  {DIM}ROS 2{RESET}   domain {domain}  nodes {nodes}'
            f'  topics {topics}  image {self.image_rate:5.1f} Hz  {tf_text}')

        if self.errors:
            lines.append(
                f'  {DIM}ERR{RESET}      {sparkline(self.errors, 44)}'
                f'  {DIM}({min(self.errors):.1f}-{max(self.errors):.1f} mm){RESET}')

        # Trim lines that do not fit into the terminal.
        lines = [line[:width - 1] for line in lines]

        out = []
        if self._drawn_lines:
            out.append(f'\x1b[{self._drawn_lines}A')
        out.append('\x1b[J')
        out.append('\n'.join(lines))
        out.append('\n')
        text = ''.join(out)
        print(text, end='', flush=True)
        self._drawn_lines = len(lines)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BadAppleDashboard()
        rclpy.spin(node)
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
