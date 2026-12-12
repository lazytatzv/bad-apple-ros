"""Bad Apple!! drawing arm.

A complete (if small) robot control pipeline that lets a real ROS 2 robot
arm draw the Bad Apple!! character:

1. **Perception** - the video frame is thresholded, the character silhouette
   is extracted (the background class is detected automatically, because the
   video alternates polarity) and resampled into a smooth reference path in
   the robot workspace.
2. **State estimation** - a constant velocity Kalman filter tracks the
   character (position + velocity) from the noisy measurements.
3. **Trajectory generation** - the path is re-parameterized by arc length and
   converted into a time law with a trapezoidal velocity profile that
   respects the velocity and acceleration limits.
4. **Inverse kinematics** - a damped least squares solver (Levenberg-
   Marquardt) with joint limits and a weighted task (position matters more
   than the tool orientation) computes the joint configuration.
5. **Rate limiting** - the joint commands are limited to the actuator
   velocity, just like a real joint space controller.

The demo draws like a plotter: it lifts the pen (no ink) while it moves to
the start of a new silhouette, draws exactly one closed contour, holds the
finished drawing for a moment and then starts the next pose.  Tracing every
video frame would only produce a black blob, so each stroke is a complete
character instead.

Everything is published with standard ROS 2 messages, so the arm can be
inspected with ``ros2 topic echo``, ``ros2 run tf2_ros tf2_echo`` and RViz.
"""

import json
import math
import threading

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from .arm_kinematics import (
    JOINT_LIMITS,
    ConstantVelocityFilter,
    PlanarArm,
    TrapezoidalProfile,
)

JOINT_NAMES = ('shoulder_joint', 'elbow_joint', 'tool_joint')

# Height of the pen tip (the paper surface) and of the arm plane.
PAPER_Z = 0.244
ARM_Z = 0.320

# Overlay heights: keep every overlay above the paper so that RViz never
# z-fights between coplanar surfaces.
PATH_Z = PAPER_Z + 0.0005
GHOST_OLD_Z = PAPER_Z + 0.0010
GHOST_Z = PAPER_Z + 0.0015
INK_Z = PAPER_Z + 0.0022

# Heavy visualization messages are published at display rate; the path only
# changes once per stroke.
MARKER_RATE = 30.0
PATH_KEEPALIVE = 1.0

# The silhouette is filled with horizontal hatch lines.  With the 8 mm ink
# the 10 mm row pitch reads as a solid black shape, while the plotter
# structure stays visible up close.  Large close-ups get coarser rows so a
# single pose never takes much longer than a few seconds.
FILL_SPACING = 0.006
FILL_MAX_SPACING = 0.020
FILL_MAX_LENGTH = 6.8


def _angle_difference(a, b):
    """Signed difference ``a - b`` wrapped to [-pi, pi)."""
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


class BadAppleArm(Node):
    """Controls the drawing arm that traces the Bad Apple!! silhouette."""

    def __init__(self):
        super().__init__('bad_apple_arm')

        self.declare_parameter('workspace_origin', [0.20, 0.05])
        self.declare_parameter('workspace_size', [0.80, 0.60])
        self.declare_parameter('max_velocity', 2.2)
        self.declare_parameter('max_acceleration', 8.0)
        self.declare_parameter('joint_velocity_limit', 12.0)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('stroke_hold', 0.9)
        self.declare_parameter('approach_tolerance', 0.004)
        self.declare_parameter('orientation_weight', 0.35)
        self.declare_parameter('tool_angle', 0.0)
        self.declare_parameter('ik_damping', 0.05)
        self.declare_parameter('ik_max_iterations', 25)
        self.declare_parameter('ik_regularization', 0.02)
        self.declare_parameter('enabled', True)

        self.origin = np.asarray(
            self.get_parameter('workspace_origin').value, dtype=float)
        self.size = np.asarray(
            self.get_parameter('workspace_size').value, dtype=float)
        self.max_velocity = float(self.get_parameter('max_velocity').value)
        self.max_acceleration = float(
            self.get_parameter('max_acceleration').value)
        self.joint_velocity_limit = float(
            self.get_parameter('joint_velocity_limit').value)
        self.stroke_hold = float(self.get_parameter('stroke_hold').value)
        self.approach_tolerance = float(
            self.get_parameter('approach_tolerance').value)
        self.orientation_weight = float(
            self.get_parameter('orientation_weight').value)
        self.tool_angle = float(self.get_parameter('tool_angle').value)
        self.damping = float(self.get_parameter('ik_damping').value)
        self.max_iterations = int(self.get_parameter('ik_max_iterations').value)
        self.ik_regularization = float(
            self.get_parameter('ik_regularization').value)
        self.enabled = bool(self.get_parameter('enabled').value)
        self.publish_rate = max(1.0, float(
            self.get_parameter('publish_rate').value))

        self.arm = PlanarArm()

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE

        self.image_sub = self.create_subscription(
            Image, '/bad_apple/image', self._on_image, qos)
        # The standard topic feeds robot_state_publisher (and therefore TF).
        self.joint_pub = self.create_publisher(JointState, '/joint_states', qos)
        self.joint_state_pub = self.create_publisher(
            JointState, '/bad_apple/arm/joint_states', qos)
        self.pose_pub = self.create_publisher(
            PoseStamped, '/bad_apple/arm/pose', qos)
        self.path_pub = self.create_publisher(
            Path, '/bad_apple/arm/path', qos)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/bad_apple/arm/markers', qos)
        self.telemetry_pub = self.create_publisher(
            String, '/bad_apple/arm/telemetry', 10)
        self.create_service(Trigger, '/bad_apple/arm/reset', self._on_reset)

        self._lock = threading.Lock()
        self._pending_path = None
        self._pending_tracker = None
        self._pending_fill = False
        self._pending_spacing = FILL_SPACING

        # Motion state.
        self.q = np.array([0.35, 1.45, -1.80])
        self.q_cmd = self.q.copy()
        self.qd = np.zeros(3)
        self.path = None
        self.cumulative = None
        self.profile = None
        self.stroke_time = 0.0
        self.speed = 0.0
        self.lap_time = 0.0
        self.lap_distance = 0.0
        self.ink_distance = 0.0
        self.previous_trail = []
        self.older_trail = []
        self.ink_width = 0.008
        self.ik_info = {'iterations': 0, 'residual': 0.0, 'limited': False}
        self.desired = np.zeros(3)
        self.actual = self.arm.forward_kinematics(self.q)
        self.last_tangent = None
        self.path_version = 0
        self.lap_count = 0
        # Visualization throttling state.
        self._last_marker_time = -1.0
        self._last_path_time = -1.0
        self._published_path_version = -1
        # Plotter state: move to the start of the silhouette without ink,
        # draw one complete contour, then hold the result for a moment.
        self.approaching = False
        self.approach_time = 0.0
        self.completed = False
        self.hold_remaining = 0.0

        # Start with the tool in the middle of the drawing workspace.
        workspace_center = self.origin + self.size / 2.0
        self.q_cmd, _ = self.arm.inverse_kinematics(
            self.q_cmd,
            np.array([workspace_center[0], workspace_center[1], 0.0]),
            damping=self.damping,
            max_iter=60,
            orientation_weight=self.orientation_weight,
        )
        self.q = self.q_cmd.copy()
        self.actual = self.arm.forward_kinematics(self.q)
        self.desired = np.array(
            [workspace_center[0], workspace_center[1], self.tool_angle])

        # Character tracker (Kalman filter).
        self.tracker = ConstantVelocityFilter(
            process_noise=0.8, measurement_noise=0.0004, dt=0.05)

        self.timer = self.create_timer(1.0 / self.publish_rate, self._tick)
        self.telemetry_timer = self.create_timer(0.1, self._publish_telemetry)

        self.get_logger().info(
            'drawing arm ready '
            f'(workspace {self.origin.tolist()} + {self.size.tolist()} m, '
            f'v_max {self.max_velocity:g} m/s, '
            f'a_max {self.max_acceleration:g} m/s2)')

    # -- perception --------------------------------------------------------
    def _on_image(self, msg):
        """Extract the silhouette of the character from the video frame."""
        if msg.encoding not in ('mono8', '8UC1'):
            return
        data = np.frombuffer(msg.data, dtype=np.uint8)
        if data.size < msg.width * msg.height:
            return
        gray = data[:msg.width * msg.height].reshape(msg.height, msg.width)

        mask = self._character_mask(gray)
        if mask is None:
            return
        mask = cv2.morphologyEx(
            mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))

        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not contours:
            return
        contour = max(contours, key=cv2.contourArea)
        if len(contour) < 8:
            return
        # Ignore tiny specks and extreme close-ups: the latter would take
        # too long to hatch and read as an undifferentiated black blob.
        area_fraction = cv2.contourArea(contour) / float(
            msg.width * msg.height)
        if area_fraction < 0.04 or area_fraction > 0.55:
            return

        result = self._silhouette_fill(contour, msg.width, msg.height)
        if result is None:
            return
        path, spacing = result
        if len(path) < 4:
            return
        # Very small characters turn into unreadable smudges on the paper;
        # wait for a frame where the character is large enough to read.
        extent = path.max(axis=0) - path.min(axis=0)
        if extent[1] < 0.16:
            return

        # Character tracker: the noisy centroid of the mask.
        ys, xs = np.nonzero(mask)
        tracker_point = None
        if xs.size:
            tracker_point = np.array([
                xs.mean() / float(msg.width),
                ys.mean() / float(msg.height),
            ])

        with self._lock:
            self._pending_path = path
            self._pending_tracker = tracker_point
            self._pending_fill = True
            self._pending_spacing = spacing

    def _character_mask(self, gray):
        """Return the binary mask of the character.

        The Bad Apple!! video alternates between white-on-black and
        black-on-white scenes, so a fixed polarity would track the
        background in roughly every other scene.  The background is the
        class whose largest contour reaches all four borders of the
        frame; the character is the other one.  If neither class fills
        the frame, the smaller class is the character.
        """
        dark = (gray < 128).astype(np.uint8)
        bright = (gray > 128).astype(np.uint8)

        contour_dark = self._largest_contour(dark)
        contour_bright = self._largest_contour(bright)
        if contour_dark is None or contour_bright is None:
            return None

        height, width = gray.shape
        full_dark = self._spans_frame(contour_dark, width, height)
        full_bright = self._spans_frame(contour_bright, width, height)

        if full_dark and not full_bright:
            return bright
        if full_bright and not full_dark:
            return dark

        area_dark = cv2.contourArea(contour_dark)
        area_bright = cv2.contourArea(contour_bright)
        return dark if area_dark <= area_bright else bright

    @staticmethod
    def _largest_contour(mask):
        """The contour with the largest area, or None."""
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not contours:
            return None
        return max(contours, key=cv2.contourArea)

    @staticmethod
    def _spans_frame(contour, width, height):
        """True if the contour touches all four borders of the frame."""
        points = contour.reshape(-1, 2)
        xs = points[:, 0]
        ys = points[:, 1]
        return (xs.min() <= 2 and ys.min() <= 2
                and xs.max() >= width - 3 and ys.max() >= height - 3)

    def _silhouette_fill(self, contour, width, height):
        """Hatch the filled silhouette with one continuous serpentine path.

        The full video frame is mapped onto the paper with a fixed scale, so
        the character keeps its position and proportions from frame to
        frame.  Every hatch row is clipped to the filled outer contour and
        consecutive rows are joined at alternating ends, which produces a
        single polyline that the plotter can draw without lifting the pen.
        """
        filled = np.zeros((height, width), np.uint8)
        cv2.fillPoly(filled, [contour.reshape(-1, 2).astype(np.int32)], 1)
        x, y, w, h = cv2.boundingRect(contour)
        if w < 2 or h < 2:
            return None

        scale = min(self.size[0] / float(width),
                    self.size[1] / float(height))
        offset = self.origin + (
            self.size - np.array([width, height], dtype=float) * scale
        ) / 2.0

        spacing_px = FILL_SPACING / scale
        max_spacing_px = FILL_MAX_SPACING / scale
        path = None
        for _ in range(5):
            rows = []
            flip = False
            first = y + spacing_px * 0.5
            for row_y in np.arange(first, y + h, spacing_px):
                row = int(round(row_y))
                if row < 0 or row >= height:
                    continue
                columns = np.nonzero(filled[row])[0]
                if columns.size < 2:
                    continue
                left = int(columns.min())
                right = int(columns.max())
                if flip:
                    left, right = right, left
                rows.append((left, row_y))
                rows.append((right, row_y))
                flip = not flip
            if len(rows) < 2:
                return None
            path = offset + np.asarray(rows, dtype=float) * scale
            length = float(np.linalg.norm(
                np.diff(path, axis=0), axis=1).sum())
            used_spacing = spacing_px * scale
            if length <= FILL_MAX_LENGTH or spacing_px >= max_spacing_px:
                break
            spacing_px = min(spacing_px * 1.35, max_spacing_px)
        return path, used_spacing

    # -- control -----------------------------------------------------------
    def _tick(self):
        dt = 1.0 / self.publish_rate

        with self._lock:
            pending = self._pending_path
            pending_fill = self._pending_fill
            pending_spacing = self._pending_spacing
            tracker_point = self._pending_tracker
            self._pending_path = None
            self._pending_fill = False
            self._pending_spacing = FILL_SPACING

        if tracker_point is not None:
            self.tracker.predict()
            self.tracker.update(tracker_point)

        if not self.enabled:
            self._publish_command(0.0, 0.0)
            self._publish_state()
            return

        if self.path is None:
            # Waiting for the first silhouette of the video.
            if pending is not None:
                self._start_stroke(pending, pending_fill, pending_spacing)
                self._approach(dt)
            else:
                self._publish_command(0.0, 0.0)
        elif self.completed:
            # Keep the finished drawing on the paper for a moment, then
            # adopt the latest pending silhouette as the next pose.
            if self.hold_remaining > 0.0:
                self.hold_remaining = max(0.0, self.hold_remaining - dt)
                self._publish_command(0.0, 0.0)
            elif pending is not None:
                self._start_stroke(pending, pending_fill, pending_spacing)
                self._approach(dt)
            else:
                self._publish_command(0.0, 0.0)
        elif self.approaching:
            # Pen up: move to the start of the silhouette without inking.
            self._approach(dt)
        else:
            self.stroke_time += dt
            self.lap_time += dt
            self.lap_distance += self.speed * dt
            self._follow_path(dt)
            if self.stroke_time >= self.profile.total_time:
                # One complete contour has been drawn.
                self.completed = True
                self.hold_remaining = self.stroke_hold
                self.speed = 0.0

        self._publish_state()

    def _orient_path(self, path):
        """Keep the traversal direction consistent with the previous stroke."""
        if self.last_tangent is None:
            return path
        best = None
        for candidate in (path, path[::-1]):
            index = int(np.argmin(
                np.linalg.norm(candidate - self.actual[0:2], axis=1)))
            rolled = np.vstack([candidate[index:], candidate[:index + 1]])
            step = rolled[1] - rolled[0]
            if np.linalg.norm(step) < 1e-9:
                continue
            angle = math.atan2(step[1], step[0])
            score = abs(_angle_difference(angle, self.last_tangent))
            if best is None or score < best[0]:
                best = (score, rolled)
        return best[1] if best is not None else path

    def _start_stroke(self, path, fill=False, spacing=FILL_SPACING):
        """Adopt a new silhouette and prepare a pen-up move to its start."""
        if path is None or len(path) < 2:
            return
        path = np.asarray(path, dtype=float)
        if fill:
            # Keep the serpentine hatch intact: simply enter it from the
            # nearer end instead of rolling the path to the closest sample.
            self.ink_width = min(0.011, max(0.008, spacing * 0.92))
            if (np.linalg.norm(path[-1] - self.actual[0:2])
                    < np.linalg.norm(path[0] - self.actual[0:2])):
                path = path[::-1].copy()
        else:
            self.ink_width = 0.008
            path = self._orient_path(path)
            # Start at the point closest to the current tool position; the
            # approach phase moves the arm there without drawing.
            index = int(np.argmin(
                np.linalg.norm(path - self.actual[0:2], axis=1)))
            path = np.vstack([path[index:], path[:index + 1]])

        deltas = np.diff(path, axis=0)
        lengths = np.linalg.norm(deltas, axis=1)
        cumulative = np.concatenate([[0.0], np.cumsum(lengths)])
        total = float(cumulative[-1])
        if total <= 1e-6:
            return

        old_path = self.path
        self.path = path
        self.cumulative = cumulative
        self.profile = TrapezoidalProfile(
            total, self.max_velocity, self.max_acceleration,
            initial_velocity=0.0)
        self.stroke_time = 0.0
        self.speed = 0.0
        self.lap_time = 0.0
        self.lap_distance = 0.0
        self.ink_distance = 0.0
        # Keep the two previous silhouettes as fading afterimages.  They make
        # the fast stroke cadence read as a motion trail instead of the
        # drawing blinking on and off.
        self.older_trail = self.previous_trail
        self.previous_trail = (
            [p.copy() for p in old_path] if old_path is not None else [])
        # New pose, fresh sheet: the previous silhouette is replaced instead
        # of accumulating into an unreadable black blob.
        self.completed = False
        self.hold_remaining = 0.0
        self.lap_count += 1
        self.path_version += 1
        distance = float(np.linalg.norm(self.actual[0:2] - path[0]))
        self.approaching = distance > self.approach_tolerance
        self.approach_time = 0.0

    def _approach(self, dt):
        """Move the pen to the start of the stroke with the pen lifted."""
        start = self.path[0]
        self.desired = np.array(
            [start[0], start[1], self.tool_angle])
        q_des, info = self._solve_ik(self.desired.copy())
        self.ik_info = info
        self._apply_joint_command(q_des, dt)

        self.approach_time += dt
        error = float(np.linalg.norm(self.actual[0:2] - start))
        if error <= self.approach_tolerance or self.approach_time > 1.5:
            # The trajectory clock starts once the pen is on the paper.
            self.approaching = False
            self.stroke_time = 0.0
            self.lap_time = 0.0
            self.lap_distance = 0.0
        self.speed = 0.0
        self._publish_command(0.0, 0.0)

    def _apply_joint_command(self, q_des, dt):
        """Rate limit and integrate a joint command (actuator constraint)."""
        max_step = self.joint_velocity_limit * dt
        delta = q_des - self.q_cmd
        norm = float(np.linalg.norm(delta))
        if norm > max_step:
            delta *= max_step / norm
        self.q_cmd = self.q_cmd + delta
        self.qd = delta / dt
        self.q = self.q_cmd.copy()
        self.actual = self.arm.forward_kinematics(self.q)

    def _follow_path(self, dt):
        """Follow the reference path with the trajectory + IK pipeline."""
        s = self.profile.distance(self.stroke_time)
        total = float(self.cumulative[-1])
        if s > total:
            s = total
        point = self._interpolate(s)
        tangent = self._tangent(s)
        if point is None:
            self._publish_command(0.0, 0.0)
            return

        self.speed = self.profile.velocity(self.stroke_time)

        # The wrist holds the pen at a constant angle, like the pen holder of
        # a plotter.  Following the contour tangent with the wrist would ask
        # the 3R arm to rotate the tool through a full turn on every closed
        # silhouette, which the joint limits cannot provide.
        self.last_tangent = tangent
        self.desired = np.array(
            [point[0], point[1], self.tool_angle])
        target = self.desired.copy()

        # Weighted task: the position error dominates the orientation error.
        q_des, info = self._solve_ik(target)
        self.ik_info = info

        # Joint velocity limit (actuator constraint).
        self._apply_joint_command(q_des, dt)

        # The drawn line is the reference contour itself, sampled by arc
        # length.  Using the reference (instead of the 50 Hz tool samples)
        # gives a smooth ink line even when the arm moves fast.
        self.ink_distance = s

        self._publish_command(self.speed, float(np.mean(self.qd)))

    def _joint_limits(self):
        """Joint limits of the current kinematic branch.

        A planar arm with three revolute joints has two branches (the elbow
        folded to the left or to the right).  Switching the branch in the
        middle of a stroke makes the tool sweep across the whole workspace,
        so the elbow is mechanically limited to the branch that is used.
        """
        lower, upper = (JOINT_LIMITS[0].copy(), JOINT_LIMITS[1].copy())
        if self.q_cmd[1] >= 0.0:
            lower[1] = 0.02
        else:
            upper[1] = -0.02
        return lower, upper

    def _solve_ik(self, target):
        """Solve the inverse kinematics with analytic seeds.

        The damped least squares solver is a local method, so it is started
        from the analytic solution of the two link chain (both elbow
        branches) in addition to the warm start.  The best candidate -- the
        one with the smallest position error -- is used, which makes the
        tracking robust even when the wrist approaches its limit.
        """
        limits = self._joint_limits()
        seeds = [self.q_cmd]
        try:
            for candidate in self.arm.analytic_ik(target, joint_limits=limits):
                # Keep the branch of the arm that is currently used.
                if np.sign(candidate[1]) == np.sign(self.q_cmd[1]):
                    seeds.append(candidate)
        except (ValueError, ZeroDivisionError):
            pass

        candidates = []
        for seed in seeds:
            candidates.append(self.arm.inverse_kinematics(
                seed,
                target,
                damping=self.damping,
                max_iter=self.max_iterations,
                joint_limits=limits,
                orientation_weight=self.orientation_weight,
            ))
        # Fallback: a pure position task.  When the wrist runs into its
        # limit the pen angle cannot be held any more -- the position has to
        # win, because that is where the pen draws.
        candidates.append(self.arm.inverse_kinematics(
            self.q_cmd,
            target,
            damping=self.damping,
            max_iter=self.max_iterations,
            joint_limits=limits,
            orientation_weight=0.0,
        ))

        best_q = None
        best_info = None
        best_score = None
        for q, info in candidates:
            pose = self.arm.forward_kinematics(q)
            position_error = float(np.linalg.norm(
                pose[0:2] - target[0:2]))
            orientation_error = abs(_angle_difference(pose[2], target[2]))
            # The regularisation keeps the solver in the current branch of
            # the kinematic chain: switching the elbow over would give a
            # slightly better position, but the joint space distance is
            # large and the rate limited arm would need seconds to get
            # there.
            joint_distance = float(np.linalg.norm(q - self.q_cmd))
            score = (position_error
                     + self.ik_regularization * joint_distance
                     + 0.02 * orientation_error)
            if best_score is None or score < best_score:
                best_q = q
                best_info = info
                best_score = score

        if best_info is not None:
            best_info['position_residual'] = float(np.linalg.norm(
                self.arm.forward_kinematics(best_q)[0:2] - target[0:2]))
        return best_q, best_info

    def _interpolate(self, s):
        """Return the workspace point at arc length ``s``."""
        if self.path is None or self.cumulative is None:
            return None
        s = max(0.0, min(float(self.cumulative[-1]), float(s)))
        index = int(np.searchsorted(self.cumulative, s))
        index = min(max(index, 1), len(self.cumulative) - 1)
        s0 = self.cumulative[index - 1]
        s1 = self.cumulative[index]
        if s1 - s0 < 1e-9:
            return self.path[index - 1]
        alpha = (s - s0) / (s1 - s0)
        return self.path[index - 1] * (1.0 - alpha) + self.path[index] * alpha

    def _tangent(self, s):
        """Direction of travel at arc length ``s`` (radians)."""
        if self.path is None:
            return 0.0
        eps = 0.01
        before = self._interpolate(max(0.0, s - eps))
        after = self._interpolate(min(float(self.cumulative[-1]), s + eps))
        if before is None or after is None:
            return 0.0
        delta = after - before
        if np.linalg.norm(delta) < 1e-9:
            return 0.0
        return float(math.atan2(delta[1], delta[0]))

    def _drawn_ink(self):
        """The part of the reference contour that has been drawn so far."""
        if self.path is None or self.cumulative is None:
            return []
        total = float(self.cumulative[-1])
        s = max(0.0, min(float(self.ink_distance), total))
        index = int(np.searchsorted(self.cumulative, s, side='right'))
        points = [p.copy() for p in self.path[:max(1, index)]]
        tip = self._interpolate(s)
        if tip is not None:
            if not points or np.linalg.norm(points[-1] - tip) > 1e-9:
                points.append(tip.copy())
        return points

    # -- publishing --------------------------------------------------------
    def _publish_command(self, speed, effort):
        """Publish the joint command and the tool pose."""
        stamp = self.get_clock().now().to_msg()

        joints = JointState()
        joints.header.stamp = stamp
        joints.name = list(JOINT_NAMES)
        joints.position = [float(v) for v in self.q_cmd]
        joints.velocity = [float(v) for v in self.qd]
        self.joint_pub.publish(joints)
        self.joint_state_pub.publish(joints)

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'base_link'
        pose.pose.position.x = float(self.actual[0])
        pose.pose.position.y = float(self.actual[1])
        pose.pose.position.z = PAPER_Z
        pose.pose.orientation.z = math.sin(self.actual[2] / 2.0)
        pose.pose.orientation.w = math.cos(self.actual[2] / 2.0)
        self.pose_pub.publish(pose)

    def _publish_state(self):
        """Publish the planned path and the RViz markers.

        The control loop runs at 50 Hz, but the path only changes once per
        stroke and the markers are comfortable at display rate.  Keeping the
        heavy messages off the 50 Hz path keeps RViz smooth even when it has
        to fall back to software rendering.
        """
        now = self.get_clock().now()
        stamp = now.to_msg()
        now_s = now.nanoseconds * 1e-9

        if (self.path_version != self._published_path_version
                or now_s - self._last_path_time >= PATH_KEEPALIVE):
            path = Path()
            path.header.stamp = stamp
            path.header.frame_id = 'base_link'
            if self.path is not None:
                for point in self.path:
                    pose = PoseStamped()
                    pose.header.stamp = stamp
                    pose.header.frame_id = 'base_link'
                    pose.pose.position.x = float(point[0])
                    pose.pose.position.y = float(point[1])
                    pose.pose.position.z = PATH_Z
                    path.poses.append(pose)
            self.path_pub.publish(path)
            self._published_path_version = self.path_version
            self._last_path_time = now_s

        if now_s - self._last_marker_time < 1.0 / MARKER_RATE:
            return
        self._last_marker_time = now_s

        markers = MarkerArray()

        ink = self._drawn_ink()
        # The previous silhouettes stay visible as faint cyan afterimages
        # while the next one is hatched, so pose changes read as a
        # continuous animation rather than a wipe.
        elapsed = max(0.0, self.stroke_time)
        ghost_alpha = 0.25 + 0.25 * math.exp(-elapsed / 0.6)
        markers.markers.append(self._line_marker(
            stamp, 'ghost_old', 2, self.older_trail, GHOST_OLD_Z,
            (0.45, 0.75, 1.0, 0.10), max(0.005, self.ink_width * 0.85)))
        markers.markers.append(self._line_marker(
            stamp, 'ghost', 1, self.previous_trail, GHOST_Z,
            (0.55, 0.85, 1.0, ghost_alpha),
            max(0.005, self.ink_width * 0.85)))
        markers.markers.append(self._line_marker(
            stamp, 'ink', 0, ink, INK_Z,
            (0.03, 0.04, 0.07, 1.0), self.ink_width))

        desired = Marker()
        desired.header.stamp = stamp
        desired.header.frame_id = 'base_link'
        desired.ns = 'target'
        desired.id = 3
        desired.type = Marker.SPHERE
        desired.action = Marker.ADD
        desired.pose.position.x = float(self.desired[0])
        desired.pose.position.y = float(self.desired[1])
        desired.pose.position.z = INK_Z + 0.012
        desired.pose.orientation.w = 1.0
        desired.scale.x = 0.014
        desired.scale.y = 0.014
        desired.scale.z = 0.014
        desired.color.r = 1.0
        desired.color.g = 0.35
        desired.color.b = 0.1
        desired.color.a = 0.9
        markers.markers.append(desired)

        # A small glowing dot at the pen tip: it makes the drawing point
        # instantly readable, like the spot of a laser.
        tip = Marker()
        tip.header.stamp = stamp
        tip.header.frame_id = 'base_link'
        tip.ns = 'tip'
        tip.id = 4
        tip.type = Marker.SPHERE
        tip.action = Marker.ADD
        tip.pose.position.x = float(self.actual[0])
        tip.pose.position.y = float(self.actual[1])
        tip.pose.position.z = INK_Z + 0.0025
        tip.pose.orientation.w = 1.0
        tip.scale.x = 0.013
        tip.scale.y = 0.013
        tip.scale.z = 0.013
        tip.color.r = 0.15
        tip.color.g = 0.95
        tip.color.b = 1.0
        tip.color.a = 0.95
        markers.markers.append(tip)

        # Status beacon above the shoulder: cyan while drawing, orange while
        # holding a finished pose, blue while moving with the pen up.
        state = self._machine_state()
        beacon_color = {
            'DRAWING': (0.10, 0.90, 1.00, 0.95),
            'APPROACH': (0.30, 0.50, 1.00, 0.85),
            'HOLD': (1.00, 0.48, 0.10, 0.95),
            'WAIT': (0.70, 0.70, 0.70, 0.60),
            'IDLE': (0.50, 0.55, 0.65, 0.55),
        }.get(state, (0.70, 0.70, 0.70, 0.60))
        beacon = Marker()
        beacon.header.stamp = stamp
        beacon.header.frame_id = 'base_link'
        beacon.ns = 'status'
        beacon.id = 5
        beacon.type = Marker.SPHERE
        beacon.action = Marker.ADD
        beacon.pose.position.x = 0.0
        beacon.pose.position.y = 0.0
        beacon.pose.position.z = 0.44
        beacon.pose.orientation.w = 1.0
        beacon.scale.x = 0.030
        beacon.scale.y = 0.030
        beacon.scale.z = 0.030
        beacon.color.r = beacon_color[0]
        beacon.color.g = beacon_color[1]
        beacon.color.b = beacon_color[2]
        beacon.color.a = beacon_color[3]
        markers.markers.append(beacon)

        self.marker_pub.publish(markers)

    @staticmethod
    def _line_marker(stamp, namespace, marker_id, points, z, color, width):
        """Build a LINE_STRIP marker (or a DELETE when there is no line)."""
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = 'base_link'
        marker.ns = namespace
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD if len(points) >= 2 else Marker.DELETE
        marker.pose.orientation.w = 1.0
        marker.scale.x = width
        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = color[3]
        for point in points:
            p = Point()
            p.x = float(point[0])
            p.y = float(point[1])
            p.z = z
            marker.points.append(p)
        return marker

    @staticmethod
    def _downsample(points, maximum):
        """Reduce a polyline to at most ``maximum`` points."""
        if points is None or len(points) < 2:
            return []
        points = np.asarray(points, dtype=float)
        step = max(1, len(points) // maximum)
        reduced = points[::step]
        if reduced[-1] is not points[-1]:
            reduced = np.vstack([reduced, points[-1]])
        return reduced

    def _machine_state(self):
        """High level plotter state for the dashboard."""
        if self.path is None:
            return 'IDLE'
        if self.approaching:
            return 'APPROACH'
        if self.completed:
            return 'HOLD' if self.hold_remaining > 0.0 else 'WAIT'
        return 'DRAWING'

    def _publish_telemetry(self):
        """Publish the control telemetry as JSON."""
        stamp = self.get_clock().now().to_msg()
        # The tracking error only makes sense while the pen is on the paper;
        # during the pen-up move the dashboard shows the travel distance.
        if self.approaching:
            error = 0.0
            travel = float(np.linalg.norm(
                self.desired[0:2] - self.actual[0:2]))
        else:
            error = float(np.linalg.norm(
                self.desired[0:2] - self.actual[0:2]))
            travel = 0.0
        progress = 0.0
        if self.cumulative is not None and self.cumulative[-1] > 1e-6:
            progress = min(1.0, self.lap_distance / float(self.cumulative[-1]))
        if self.completed:
            progress = 1.0

        payload = {
            'stamp': stamp.sec + stamp.nanosec * 1e-9,
            'machine_state': self._machine_state(),
            'joint_positions': [float(v) for v in self.q_cmd],
            'joint_velocities': [float(v) for v in self.qd],
            'joint_names': list(JOINT_NAMES),
            'tool': [float(v) for v in self.actual],
            'desired': [float(v) for v in self.desired],
            'error_mm': error * 1000.0,
            'travel_mm': travel * 1000.0,
            'progress': progress,
            'stroke_time': self.lap_time,
            'lap': self.lap_count,
            'pose': self.lap_count,
            'path_version': self.path_version,
            'path_length': float(self.cumulative[-1]) if self.cumulative is not None else 0.0,
            'path_points': int(self.path.shape[0]) if self.path is not None else 0,
            'path_bounds': ([float(v) for v in self.path.min(axis=0)]
                            + [float(v) for v in self.path.max(axis=0)])
            if self.path is not None else [0.0, 0.0, 0.0, 0.0],
            'trail': [[float(p[0]), float(p[1])]
                      for p in self._downsample(self._drawn_ink(), 160)],
            'path': [[float(p[0]), float(p[1])]
                     for p in self._downsample(self.path, 160)]
            if self.path is not None else [],
            'command_speed': float(self.speed),
            'peak_speed': float(self.profile.peak_velocity)
            if self.profile is not None else 0.0,
            'total_time': float(self.profile.total_time)
            if self.profile is not None else 0.0,
            'ik': {
                'iterations': int(self.ik_info.get('iterations', 0)),
                'residual_mm': float(self.ik_info.get('residual', 0.0)) * 1000.0,
                'position_residual_mm': float(
                    self.ik_info.get('position_residual', 0.0)) * 1000.0,
                'limited': bool(self.ik_info.get('limited', False)),
                'damping': float(self.damping),
            },
            'tracker': {
                'position': [float(v) for v in self.tracker.position],
                'velocity': [float(v) for v in self.tracker.velocity],
                'sigma_mm': float(self.tracker.position_sigma) * 1000.0,
                'innovation_mm': float(self.tracker.innovation) * 1000.0,
            },
        }
        message = String()
        message.data = json.dumps(payload)
        self.telemetry_pub.publish(message)

    def _on_reset(self, request, response):
        self.ink_distance = 0.0
        self.previous_trail = []
        self.older_trail = []
        self.path = None
        self.cumulative = None
        self.profile = None
        self.completed = False
        self.approaching = False
        self.hold_remaining = 0.0
        self.last_tangent = None
        self.path_version += 1
        self.ink_width = 0.008
        with self._lock:
            self._pending_path = None
            self._pending_fill = False
            self._pending_spacing = FILL_SPACING
        workspace_center = self.origin + self.size / 2.0
        self.q_cmd, _ = self.arm.inverse_kinematics(
            self.q_cmd,
            np.array([workspace_center[0], workspace_center[1], 0.0]),
            damping=self.damping,
            max_iter=60,
            orientation_weight=self.orientation_weight,
        )
        self.q = self.q_cmd.copy()
        self.qd = np.zeros(3)
        self.actual = self.arm.forward_kinematics(self.q)
        self.desired = np.array(
            [workspace_center[0], workspace_center[1], self.tool_angle])
        self.stroke_time = 0.0
        self.speed = 0.0
        self.lap_time = 0.0
        self.lap_distance = 0.0
        self.lap_count = 0
        self.last_tangent = None
        response.success = True
        response.message = 'arm reset'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BadAppleArm()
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
