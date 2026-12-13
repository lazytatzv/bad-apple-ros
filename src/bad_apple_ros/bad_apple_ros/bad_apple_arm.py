"""Bad Apple!! drawing arm.

A complete robot control pipeline that lets two ROS 2 robot arms cooperate
to draw one Bad Apple!! character.  The silhouette is split at the canvas
centre: arm 1 draws the left half and arm 2 draws the right half.  There is
only one image, never a mirrored duplicate.

Pipeline (one shared video -> one shared silhouette -> two path workers):

1. **Perception** - the video frame is thresholded, the character silhouette
   is extracted and resampled into a smooth reference path in the workspace.
2. **State estimation** - a Kalman filter tracks the character from the noisy
   measurements.
3. **Trajectory generation** - the path is turned into a time law with a
   trapezoidal velocity profile respecting velocity/acceleration limits.
4. **Inverse kinematics** - damped least squares with analytic seeds computes
   the joint configuration for each arm.
5. **Rate limiting** - joint commands are limited to actuator velocity.

Each arm follows its own geometric path and trapezoidal time law.  The
contours are cut and joined with pen-up moves at the centre line, so the two
halves meet without overlapping and both actuators do useful work.

Everything is published with standard ROS 2 messages (TF, JointState,
MarkerArray, Path) so it can be inspected in RViz.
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
from std_msgs.msg import ColorRGBA, Empty, Float64, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from .arm_kinematics import (
    JOINT_LIMITS,
    ConstantVelocityFilter,
    PlanarArm,
    TrapezoidalProfile,
    image_to_world,
    mask_to_rectangles,
    resample_polyline,
)

JOINT_NAMES_1 = ('shoulder_joint', 'elbow_joint', 'tool_joint')
JOINT_NAMES_2 = ('shoulder_joint_2', 'elbow_joint_2', 'tool_joint_2')
ALL_JOINT_NAMES = JOINT_NAMES_1 + JOINT_NAMES_2

# Height of the pen tip (the paper surface) and of the arm plane.
PAPER_Z = 0.244
ARM_Z = 0.320

# Overlay heights: keep every overlay above the paper.
PATH_Z = PAPER_Z + 0.0005
# The thin live guide is the current video frame drawn directly under the
# thick robot ink.  It updates at the image rate (30 Hz) and carries the
# smooth animation even while the physical arms are still tracing a pose.
GUIDE_Z = PAPER_Z + 0.0012
GUIDE_WIDTH = 0.0022
GUIDE_COLOR = (0.20, 0.28, 0.38, 0.58)
MAX_GUIDE_STRIPS = 16
# The silhouette is filled like a shadow puppet: a warm, translucent colour
# below the thin guide and the black robot ink.  The fill and guide sit on an
# opaque paper-surface marker, because the RobotModel's translucent paper
# link would otherwise be blended over them and wash the colours out.
FILL_Z = PAPER_Z + 0.0008
# Opaque vermilion.  The paper marker below it is opaque as well, so the
# silhouette reads as a solid shadow-puppet body instead of a pale wash.
FILL_COLOR = (0.90, 0.045, 0.020, 1.0)
INK_Z = PAPER_Z + 0.0026
INK_Z_2 = PAPER_Z + 0.0036  # arm 2 slightly higher so the two inks don't fight

# Heavy visualization messages are published at display rate; the path only
# changes once per stroke.
MARKER_RATE = 30.0
PATH_KEEPALIVE = 1.0

# Work-sharing centre line.  Arm 1 draws x <= centre, arm 2 draws x > centre.
# Arm 2's physical base is rotated by 180 degrees, so its local coordinates are
# related to world coordinates by a point reflection about this centre.
CANVAS_CENTER = np.array([0.78, 0.60])
# The image is scaled to 94 % of the paper.  At 1.60 x 1.20 m the artwork is
# about 23 % wider and taller than the original 1.30 x 0.975 m sheet while the
# arm bases stay outside the sheet (no pedestal intrudes into the drawing).
IMAGE_MARGIN = 0.94
MAX_INK_STRIPS = 32

# The pose is drawn as line art: every closed contour of the character
# (outline plus inner details such as the eyes) is traced with the fixed
# frame-to-paper mapping.  Loops below these thresholds are specks/jitter.
LOOP_MIN_AREA = 60.0         # px^2 in the 640x480 video frame
LOOP_MIN_PERIMETER = 35.0    # px
MAX_LOOPS = 12
LOOP_SPACING = 0.0030        # resample step on the paper [m]


def _angle_difference(a, b):
    """Signed difference ``a - b`` wrapped to [-pi, pi)."""
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


class Arm:
    """Per-arm motion + IK state (PlanarArm kinematics)."""

    def __init__(self, name, joint_names, mirrored=False):
        self.name = name
        self.joint_names = joint_names
        self.mirrored = mirrored
        self.kin = PlanarArm()
        self.q = np.array([0.35, 1.45, -1.80])
        self.q_cmd = self.q.copy()
        self.qd = np.zeros(3)
        self.path = None          # reference path (local coords for this arm)
        self.cumulative = None
        self.profile = None
        self.stroke_time = 0.0
        self.speed = 0.0
        self.lap_time = 0.0
        self.lap_distance = 0.0
        self.ink_distance = 0.0
        self.pen_up = []
        self.latest_completed = None
        self.ink_width = 0.007
        self.ik_info = {'iterations': 0, 'residual': 0.0, 'limited': False}
        self.desired = np.zeros(3)
        self.actual = self.kin.forward_kinematics(self.q)
        self.last_tangent = None
        self.path_version = 0
        self.approaching = False
        self.approach_time = 0.0
        self.completed = False
        self.hold_remaining = 0.0

    def world_position(self):
        """Tool tip position in world coords (mirror applied for arm 2)."""
        p = self.actual[0:2].copy()
        if self.mirrored:
            p = 2.0 * CANVAS_CENTER - p
        return p

    def reset_to_center(self, damping, max_iter, orientation_weight):
        centre = np.array([0.0, 0.0, 0.0])  # local centre = canvas centre maps here
        self.q_cmd, _ = self.kin.inverse_kinematics(
            self.q_cmd, centre, damping=damping, max_iter=max_iter,
            orientation_weight=orientation_weight)
        self.q = self.q_cmd.copy()
        self.actual = self.kin.forward_kinematics(self.q)
        self.desired = np.array([0.0, 0.0, 0.0])


def wrap_to_pi(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


class BadAppleArm(Node):
    """Controls the (one or two) drawing arm(s) tracing the silhouette."""

    def __init__(self):
        super().__init__('bad_apple_arm')

        self.declare_parameter('workspace_origin', [-0.02, 0.0])
        self.declare_parameter('workspace_size', [1.60, 1.20])
        self.declare_parameter('max_velocity', 6.0)
        self.declare_parameter('max_acceleration', 30.0)
        self.declare_parameter('joint_velocity_limit', 16.0)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('stroke_hold', 0.12)
        self.declare_parameter('approach_tolerance', 0.004)
        self.declare_parameter('orientation_weight', 0.35)
        self.declare_parameter('tool_angle', 0.0)
        self.declare_parameter('ik_damping', 0.05)
        self.declare_parameter('ik_max_iterations', 25)
        self.declare_parameter('ik_regularization', 0.02)
        self.declare_parameter('arm_count', 2)
        self.declare_parameter('enabled', True)
        # Sheet-sync mode: the background video keeps playing at full speed
        # while the arms draw one complete line-art sheet at a time.  Each
        # sheet traces a frame requested a few seconds in advance, with the
        # stroke speed continuously adjusted so the sheet is finished exactly
        # when that frame appears in the background.
        self.declare_parameter('sync', False)
        self.declare_parameter('sheet_lead', 4.0)
        self.declare_parameter('end_hold', 0.0)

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
        self.max_iterations = int(
            self.get_parameter('ik_max_iterations').value)
        self.ik_regularization = float(
            self.get_parameter('ik_regularization').value)
        self.arm_count = max(1, min(2, int(
            self.get_parameter('arm_count').value)))
        self.enabled = bool(self.get_parameter('enabled').value)
        self.sync = bool(self.get_parameter('sync').value)
        self.sheet_lead = max(0.5, float(
            self.get_parameter('sheet_lead').value))
        self.end_hold = max(0.0, float(self.get_parameter('end_hold').value))
        self.publish_rate = max(1.0, float(
            self.get_parameter('publish_rate').value))

        # One or two arms.  Arm 2 is mounted on the opposite side of the
        # canvas (rotated 180 deg) and draws the right half of the image.
        self.arms = [
            Arm('arm1', JOINT_NAMES_1, mirrored=False),
        ]
        if self.arm_count >= 2:
            self.arms.append(Arm('arm2', JOINT_NAMES_2, mirrored=True))

        for arm in self.arms:
            arm.reset_to_center(self.damping, self.max_iterations,
                                self.orientation_weight)

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE

        self.image_sub = self.create_subscription(
            Image, '/bad_apple/image', self._on_image, qos)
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
        self.sheet_done_pub = self.create_publisher(
            Empty, '/bad_apple/sheet_done', 10)
        self.frame_request_pub = self.create_publisher(
            Float64, '/bad_apple/frame_request', 10)
        self.create_subscription(
            Float64, '/bad_apple/video_time', self._on_video_time, 10)
        self.create_subscription(
            Image, '/bad_apple/preview_image', self._on_preview, qos)
        # Sheet-sync state machine: request -> preview -> draw -> hold.
        self._sheet_state = 'request'
        self._sheet_target = 0.0
        self._sheet_hold_end = 0.0
        self._preview_deadline = 0.0
        self._video_time = 0.0
        self.create_service(Trigger, '/bad_apple/arm/reset', self._on_reset)

        self._lock = threading.Lock()
        self._pending_path = None
        self._pending_tracker = None
        self._latest_guide = []
        self._latest_fill = None

        # Motion state (shared: one path, both arms follow the same timing).
        self.path = None
        self.cumulative = None
        self.profile = None
        self.stroke_time = 0.0
        self.speed = 0.0
        self.lap_time = 0.0
        self.lap_distance = 0.0
        self.lap_count = 0
        self.path_version = 0
        self.approaching = False
        self.approach_time = 0.0
        self.completed = False
        self.hold_remaining = 0.0
        self.ik_info = {'iterations': 0, 'residual': 0.0, 'limited': False}
        self.desired = np.zeros(3)
        self.last_tangent = None
        # Visualization throttling.
        self._last_marker_time = -1.0
        self._last_path_time = -1.0
        self._published_path_version = -1

        self.tracker = ConstantVelocityFilter(
            process_noise=0.8, measurement_noise=0.0004, dt=0.05)

        self.timer = self.create_timer(1.0 / self.publish_rate, self._tick)
        self.telemetry_timer = self.create_timer(0.1, self._publish_telemetry)

        self.get_logger().info(
            'drawing arm ready '
            f'(workspace {self.origin.tolist()} + {self.size.tolist()} m, '
            f'arms={self.arm_count}, '
            f'v_max {self.max_velocity:g} m/s, '
            f'a_max {self.max_acceleration:g} m/s2)')

    # -- perception --------------------------------------------------------
    def _on_image(self, msg):
        """Background stream: update the live guide and silhouette fill.

        In sheet-sync mode the background never supplies stroke paths; the
        sheets are drawn from future preview frames instead.
        """
        result = self._extract_path(msg)
        if result is None:
            return
        path, pen_up, mask, tracker_point = result

        # The guide is the complete current silhouette, not just the part the
        # arms have reached.  It is published at the image rate and gives the
        # animation its 30 fps smoothness; the thick ink is the robot layer.
        guide = self._strips_of(path, pen_up)
        fill = self._fill_marker(
            mask_to_rectangles(mask), msg.width, msg.height)

        with self._lock:
            if not self.sync:
                self._pending_path = path
                # pen_up is shared between arms (same geometry).
                self._pending_pen_up = pen_up
            self._pending_tracker = tracker_point
            self._latest_guide = guide
            self._latest_fill = fill

    def _on_video_time(self, msg):
        self._video_time = float(msg.data)

    def _on_preview(self, msg):
        """A requested future frame arrived: draw it as the next sheet."""
        if not self.sync or self._sheet_state != 'preview':
            return
        result = self._extract_path(msg)
        if result is None:
            # Blank or unusable frame: pick another target right away.
            self._sheet_state = 'request'
            return
        path, pen_up = result[0], result[1]
        self._start_stroke(path, pen_up)
        self._sheet_state = 'draw' if self.path is not None else 'request'

    def _extract_path(self, msg):
        """Contour extraction shared by the background and preview streams.

        Returns ``(path, pen_up, mask, tracker_point)`` or ``None`` when the
        frame has no usable character silhouette.
        """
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

        raw, _ = cv2.findContours(
            mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_NONE)
        loops = []
        for contour in raw:
            area = cv2.contourArea(contour)
            perimeter = cv2.arcLength(contour, True)
            if area < LOOP_MIN_AREA or perimeter < LOOP_MIN_PERIMETER:
                continue
            loops.append((area, contour))
        if not loops:
            return
        loops.sort(key=lambda item: item[0], reverse=True)
        area_fraction = loops[0][0] / float(msg.width * msg.height)
        if area_fraction < 0.02 or area_fraction > 0.60:
            return

        with self._lock:
            tool = self.arms[0].actual[0:2].copy()
        result = self._silhouette_path(
            [contour for _, contour in loops[:MAX_LOOPS]],
            msg.width, msg.height, tool)
        if result is None:
            return
        path, pen_up = result
        if len(path) < 8:
            return
        extent = path.max(axis=0) - path.min(axis=0)
        if extent[1] < 0.16:
            return

        ys, xs = np.nonzero(mask)
        tracker_point = None
        if xs.size:
            tracker_point = np.array([
                xs.mean() / float(msg.width),
                ys.mean() / float(msg.height),
            ])
        return path, pen_up, mask, tracker_point

    def _character_mask(self, gray):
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
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not contours:
            return None
        return max(contours, key=cv2.contourArea)

    @staticmethod
    def _spans_frame(contour, width, height):
        points = contour.reshape(-1, 2)
        xs = points[:, 0]
        ys = points[:, 1]
        return (xs.min() <= 2 and ys.min() <= 2
                and xs.max() >= width - 3 and ys.max() >= height - 3)

    def _silhouette_path(self, contours, width, height, tool):
        loops = []
        for contour in contours:
            pixels = contour.reshape(-1, 2).astype(float)
            if len(pixels) < 8:
                continue
            # Remove pixel-level staircase noise before mapping; the source
            # coordinates themselves stay in the original fixed scale.
            kernel = np.ones(3) / 3.0
            for axis in range(2):
                padded = np.pad(pixels[:, axis], 1, mode='edge')
                pixels[:, axis] = np.convolve(padded, kernel, mode='valid')
            loop, _ = image_to_world(
                pixels, width, height, self.origin, self.size)
            loop = np.vstack([loop, loop[:1]])
            perimeter = float(np.linalg.norm(
                np.diff(loop, axis=0), axis=1).sum())
            count = int(np.clip(perimeter / LOOP_SPACING, 24, 360))
            loops.append(resample_polyline(loop, count))
        if not loops:
            return None

        parts = []
        pen_up = []
        cursor = np.asarray(tool, dtype=float)
        length = 0.0
        for loop in loops:
            entry = int(np.argmin(np.linalg.norm(loop - cursor, axis=1)))
            ordered = np.vstack([loop[entry:], loop[:entry + 1]])
            if parts:
                start = length
                length += float(np.linalg.norm(ordered[0] - parts[-1][-1]))
                pen_up.append((start, length))
            length += float(np.linalg.norm(
                np.diff(ordered, axis=0), axis=1).sum())
            parts.append(ordered)
            cursor = ordered[-1]
        return np.vstack(parts), pen_up

    # -- control -----------------------------------------------------------
    def _tick(self):
        dt = 1.0 / self.publish_rate

        with self._lock:
            pending = self._pending_path
            pending_pen_up = getattr(self, '_pending_pen_up', None)
            tracker_point = self._pending_tracker
            self._pending_path = None
            self._pending_tracker = None

        if tracker_point is not None:
            self.tracker.predict()
            self.tracker.update(tracker_point)

        if not self.enabled:
            for arm in self.arms:
                self._publish_command(arm, 0.0, 0.0)
            self._publish_state()
            return

        if self.path is None:
            if pending is not None:
                self._start_stroke(pending, pending_pen_up)
                self._approach(dt)
            else:
                for arm in self.arms:
                    self._publish_command(arm, 0.0, 0.0)
        elif self.completed:
            if self.hold_remaining > 0.0:
                self.hold_remaining = max(0.0, self.hold_remaining - dt)
                for arm in self.arms:
                    self._publish_command(arm, 0.0, 0.0)
            elif pending is not None:
                self._start_stroke(pending, pending_pen_up)
                self._approach(dt)
            else:
                for arm in self.arms:
                    self._publish_command(arm, 0.0, 0.0)
        elif self.approaching:
            self._approach(dt)
        else:
            step = dt
            if self.sync and self._sheet_state == 'draw':
                # Closed-loop timing: finish the sheet exactly when the
                # target frame appears in the background video.
                remaining = self._sheet_target - self._video_time
                left = max(0.0, self.profile.total_time - self.stroke_time)
                step = dt * min(max(left / max(remaining, 1e-3), 0.02), 50.0)
            self.stroke_time += step
            self.lap_time += dt
            self.lap_distance += self.speed * dt
            self._follow_path(dt)
            if self.stroke_time >= self.profile.total_time:
                self.completed = True
                self.hold_remaining = self.stroke_hold
                self.speed = 0.0

        if self.sync:
            self._update_sheet()

        self._publish_state()

    def _update_sheet(self):
        """Sheet-sync state machine: request -> preview -> draw -> hold."""
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if self._sheet_state == 'request':
            if self._video_time <= 0.0:
                return
            self._sheet_target = self._video_time + self.sheet_lead
            self.frame_request_pub.publish(
                Float64(data=float(self._sheet_target)))
            self._preview_deadline = now_s + 1.0
            self._sheet_state = 'preview'
        elif self._sheet_state == 'preview':
            if now_s > self._preview_deadline:
                self._sheet_state = 'request'
        elif self._sheet_state == 'draw':
            if self.path is not None and self.completed:
                # The ink now matches the background frame exactly; ask the
                # video to hold this frame so the match is visible.
                self.sheet_done_pub.publish(Empty())
                self._sheet_hold_end = now_s + self.end_hold
                self._sheet_state = 'hold'
                self.get_logger().info(
                    f'sheet complete at video t={self._video_time:.2f}s '
                    f'(target {self._sheet_target:.2f}s)')
        elif self._sheet_state == 'hold':
            if now_s >= self._sheet_hold_end:
                self._clear_sheet()
                self._sheet_state = 'request'

    def _start_stroke(self, path, pen_up=None):
        if path is None or len(path) < 2:
            return
        path = np.asarray(path, dtype=float)
        for arm in self.arms:
            arm.ink_width = 0.007

        deltas = np.diff(path, axis=0)
        lengths = np.linalg.norm(deltas, axis=1)
        cumulative = np.concatenate([[0.0], np.cumsum(lengths)])
        total = float(cumulative[-1])
        if total <= 1e-6:
            return

        # Keep the just-completed stroke fully visible while the arms travel
        # pen-up to the next pose (flicker-free carryover, opaque -- no faint
        # ghost frames).
        for arm in self.arms:
            if arm.path is not None and arm.cumulative is not None:
                arm.latest_completed = (
                    arm.path, arm.pen_up, arm.cumulative)

        self.path = path
        self.pen_up = [tuple(pair) for pair in (pen_up or [])]
        self.cumulative = cumulative
        self.stroke_time = 0.0
        self.speed = 0.0
        self.lap_time = 0.0
        self.lap_distance = 0.0
        # New pose: arm states are re-initialised below per arm.
        self.completed = False
        self.hold_remaining = 0.0
        self.lap_count += 1
        self.path_version += 1
        self.approach_time = 0.0

        # Cut every pen-down contour at the share line and give each arm its
        # own ordered compound path.  Arm 2's local frame is point-reflected
        # by its 180-degree base mount.
        split_paths = self._cooperative_paths(path, self.pen_up)
        shared_profile = TrapezoidalProfile(
            total, self.max_velocity, self.max_acceleration,
            initial_velocity=0.0)
        profiles = []
        for arm, (arm_path, arm_pen_up) in zip(self.arms, split_paths):
            arm.path = arm_path
            arm.pen_up = [tuple(pair) for pair in arm_pen_up]
            arm.stroke_time = 0.0
            arm.speed = 0.0
            arm.lap_time = 0.0
            arm.lap_distance = 0.0
            arm.ink_distance = 0.0
            arm.completed = False
            arm.hold_remaining = 0.0
            arm.approach_time = 0.0
            if arm_path is None or len(arm_path) < 2:
                arm.cumulative = None
                arm.profile = TrapezoidalProfile(
                    0.0, self.max_velocity, self.max_acceleration)
                arm.approaching = False
                arm.completed = True
                arm.desired = np.array(
                    [arm.actual[0], arm.actual[1], self.tool_angle])
                continue
            arm.cumulative = np.concatenate(
                [[0.0], np.cumsum(np.linalg.norm(
                    np.diff(arm_path, axis=0), axis=1))])
            arm.profile = TrapezoidalProfile(
                float(arm.cumulative[-1]), self.max_velocity,
                self.max_acceleration, initial_velocity=0.0)
            profiles.append(arm.profile)
            arm.approaching = bool(
                np.linalg.norm(arm.actual[0:2] - arm_path[0])
                > self.approach_tolerance)
            arm.desired = np.array(
                [arm_path[0][0], arm_path[0][1], self.tool_angle])
        self.profile = max(
            profiles, key=lambda item: item.total_time,
            default=shared_profile)
        self.approaching = any(arm.approaching for arm in self.arms)

    def _approach(self, dt):
        self.approach_time += dt
        for arm in self.arms:
            if arm.path is None:
                arm.qd = np.zeros(3)
                continue
            start = arm.path[0]
            arm.desired = np.array(
                [start[0], start[1], self.tool_angle])
            q_des, info = self._solve_ik(arm, arm.desired.copy())
            arm.ik_info = info
            self._apply_joint_command(arm, q_des, dt)
            error = float(np.linalg.norm(arm.actual[0:2] - start))
            if (error <= self.approach_tolerance
                    or self.approach_time > 1.5):
                arm.approaching = False
                if error <= self.approach_tolerance:
                    arm.qd = np.zeros(3)
        self.approaching = any(arm.approaching for arm in self.arms)
        if not self.approaching:
            self.stroke_time = 0.0
            self.lap_time = 0.0
            self.lap_distance = 0.0
        self.speed = 0.0
        self.desired = self.arms[0].desired.copy()
        for arm in self.arms:
            self._publish_command(arm, 0.0, 0.0)

    def _apply_joint_command(self, arm, q_des, dt):
        max_step = self.joint_velocity_limit * dt
        delta = q_des - arm.q_cmd
        norm = float(np.linalg.norm(delta))
        if norm > max_step:
            delta *= max_step / norm
        arm.q_cmd = arm.q_cmd + delta
        arm.qd = delta / dt
        arm.q = arm.q_cmd.copy()
        arm.actual = arm.kin.forward_kinematics(arm.q)

    def _follow_path(self, dt):
        max_speed = 0.0
        for arm in self.arms:
            if (arm.path is None or arm.cumulative is None
                    or arm.profile is None):
                arm.qd = np.zeros(3)
                self._publish_command(arm, 0.0, 0.0)
                continue

            total = float(arm.cumulative[-1])
            s = min(float(arm.profile.distance(self.stroke_time)), total)
            arm.ink_distance = s
            arm.completed = self.stroke_time >= arm.profile.total_time
            arm.speed = (0.0 if arm.completed else
                         float(arm.profile.velocity(self.stroke_time)))
            max_speed = max(max_speed, arm.speed)

            point = self._interpolate(s, arm)
            if point is not None:
                arm.desired = np.array(
                    [point[0], point[1], self.tool_angle])
                q_des, info = self._solve_ik(arm, arm.desired.copy())
                arm.ik_info = info
                self._apply_joint_command(arm, q_des, dt)
            else:
                arm.qd = np.zeros(3)
            self._publish_command(
                arm, arm.speed, float(np.mean(arm.qd)))

        self.speed = max_speed
        self.desired = self.arms[0].desired.copy()
        arm0 = self.arms[0]
        if arm0.cumulative is not None:
            tangent_s = min(
                float(arm0.profile.distance(self.stroke_time)),
                float(arm0.cumulative[-1]))
            self.last_tangent = self._tangent(tangent_s, arm0)
        self.ink_distance = max(
            arm.ink_distance for arm in self.arms)

    def _joint_limits(self, arm):
        lower, upper = (JOINT_LIMITS[0].copy(), JOINT_LIMITS[1].copy())
        if arm.q_cmd[1] >= 0.0:
            lower[1] = 0.02
        else:
            upper[1] = -0.02
        return lower, upper

    def _solve_ik(self, arm, target):
        limits = self._joint_limits(arm)
        seeds = [arm.q_cmd]
        try:
            for candidate in arm.kin.analytic_ik(target, joint_limits=limits):
                if np.sign(candidate[1]) == np.sign(arm.q_cmd[1]):
                    seeds.append(candidate)
        except (ValueError, ZeroDivisionError):
            pass

        candidates = []
        for seed in seeds:
            candidates.append(arm.kin.inverse_kinematics(
                seed, target, damping=self.damping, max_iter=self.max_iterations,
                joint_limits=limits, orientation_weight=self.orientation_weight))
        candidates.append(arm.kin.inverse_kinematics(
            arm.q_cmd, target, damping=self.damping, max_iter=self.max_iterations,
            joint_limits=limits, orientation_weight=0.0))

        best_q = None
        best_info = None
        best_score = None
        for q, info in candidates:
            pose = arm.kin.forward_kinematics(q)
            position_error = float(np.linalg.norm(pose[0:2] - target[0:2]))
            orientation_error = abs(_angle_difference(pose[2], target[2]))
            joint_distance = float(np.linalg.norm(q - arm.q_cmd))
            score = (position_error
                     + self.ik_regularization * joint_distance
                     + 0.02 * orientation_error)
            if best_score is None or score < best_score:
                best_q = q
                best_info = info
                best_score = score

        if best_info is not None:
            best_info['position_residual'] = float(np.linalg.norm(
                arm.kin.forward_kinematics(best_q)[0:2] - target[0:2]))
        self.ik_info = best_info or self.ik_info
        return best_q, self.ik_info

    def _interpolate(self, s, arm=None):
        path = self.path if arm is None else arm.path
        cumulative = self.cumulative if arm is None else arm.cumulative
        if path is None or cumulative is None:
            return None
        s = max(0.0, min(float(cumulative[-1]), float(s)))
        index = int(np.searchsorted(cumulative, s))
        index = min(max(index, 1), len(cumulative) - 1)
        s0 = cumulative[index - 1]
        s1 = cumulative[index]
        if s1 - s0 < 1e-9:
            return path[index - 1]
        alpha = (s - s0) / (s1 - s0)
        return path[index - 1] * (1.0 - alpha) + path[index] * alpha

    def _tangent(self, s, arm=None):
        path = self.path if arm is None else arm.path
        cumulative = self.cumulative if arm is None else arm.cumulative
        if path is None or cumulative is None:
            return 0.0
        eps = 0.01
        before = self._interpolate(max(0.0, s - eps), arm)
        after = self._interpolate(min(float(cumulative[-1]), s + eps), arm)
        if before is None or after is None:
            return 0.0
        delta = after - before
        if np.linalg.norm(delta) < 1e-9:
            return 0.0
        return float(math.atan2(delta[1], delta[0]))

    def _point_at(self, path, cumulative, s):
        total = float(cumulative[-1])
        s = min(max(s, 0.0, ), total)
        index = int(np.searchsorted(cumulative, s, side='right'))
        index = min(max(index, 1), len(cumulative) - 1)
        a = (s - cumulative[index - 1]) / max(
            1e-9, cumulative[index] - cumulative[index - 1])
        return path[index - 1] * (1.0 - a) + path[index] * a

    def _strips_of(self, path, pen_up, upto=None):
        if path is None or len(path) < 2:
            return []
        deltas = np.diff(path, axis=0)
        cumulative = np.concatenate(
            [[0.0], np.cumsum(np.linalg.norm(deltas, axis=1))])
        total = float(cumulative[-1])
        s = total if upto is None else max(0.0, min(float(upto), total))
        segments = []
        start = 0.0
        for a, b in pen_up or []:
            a, b = min(a, s), min(b, s)
            if a > start:
                segments.append((start, a))
            start = max(start, b)
        if s > start:
            segments.append((start, s))
        strips = []
        for s0, s1 in segments:
            if s1 - s0 < 1e-6:
                continue
            i0 = int(np.searchsorted(cumulative, s0, side='left'))
            i1 = int(np.searchsorted(cumulative, s1, side='left'))
            strip = [self._point_at(path, cumulative, s0)]
            strip.extend(path[i0:i1])
            strip.append(self._point_at(path, cumulative, s1))
            if len(strip) >= 2:
                strips.append(np.asarray(strip))
        return strips

    @staticmethod
    def _split_at_share_line(strip):
        """Cut one pen-down contour into its left and right work pieces."""
        strip = np.asarray(strip, dtype=float)
        if len(strip) < 2:
            return [], []
        center_x = float(CANVAS_CENTER[0])
        halves = ([], [])
        for p0, p1 in zip(strip[:-1], strip[1:]):
            x0 = float(p0[0] - center_x)
            dx = float(p1[0] - p0[0])
            for side in (0, 1):
                lo, hi = 0.0, 1.0
                if abs(dx) < 1e-12:
                    # Assign a line exactly on the share line to arm 1 only.
                    if (side == 0 and x0 > 1e-9) or (
                            side == 1 and x0 <= 1e-9):
                        continue
                elif side == 0:
                    if dx > 0.0:
                        hi = min(hi, -x0 / dx)
                    else:
                        lo = max(lo, -x0 / dx)
                else:
                    if dx > 0.0:
                        lo = max(lo, -x0 / dx)
                    else:
                        hi = min(hi, -x0 / dx)
                lo = max(0.0, min(1.0, lo))
                hi = max(0.0, min(1.0, hi))
                if hi - lo <= 1e-10:
                    continue
                p_start = p0 + (p1 - p0) * lo
                p_end = p0 + (p1 - p0) * hi
                sections = halves[side]
                if (sections
                        and np.linalg.norm(sections[-1][-1] - p_start) < 1e-9):
                    sections[-1].append(p_end)
                else:
                    sections.append([p_start, p_end])
        return (
            [np.asarray(item) for item in halves[0]],
            [np.asarray(item) for item in halves[1]],
        )

    @staticmethod
    def _join_segments(segments):
        """Concatenate pen-down pieces, inserting explicit pen-up moves."""
        parts = []
        pen_up = []
        length = 0.0
        for segment in segments:
            segment = np.asarray(segment, dtype=float)
            if len(segment) < 2:
                continue
            segment_length = float(np.linalg.norm(
                np.diff(segment, axis=0), axis=1).sum())
            if segment_length <= 1e-6:
                continue
            if parts:
                start = length
                length += float(np.linalg.norm(
                    segment[0] - parts[-1][-1]))
                if length - start > 1e-9:
                    pen_up.append((start, length))
            length += segment_length
            parts.append(segment)
        if not parts:
            return None, []
        return np.vstack(parts), pen_up

    def _cooperative_paths(self, path, pen_up):
        """Split one silhouette into one ordered path per arm."""
        if len(self.arms) < 2:
            return [(np.asarray(path, dtype=float), list(pen_up or []))]

        world_halves = ([], [])
        for strip in self._strips_of(path, pen_up):
            left, right = self._split_at_share_line(strip)
            world_halves[0].extend(left)
            world_halves[1].extend(right)

        result = []
        for arm, segments in zip(self.arms, world_halves):
            if arm.mirrored:
                segments = [
                    2.0 * CANVAS_CENTER - segment
                    for segment in segments
                ]
            result.append(self._join_segments(segments))
        return result

    def _drawn_ink(self, arm):
        """Ink strips drawn so far by ``arm``.

        While the arm travels pen-up to the next pose the previous completed
        drawing stays fully visible (opaque), so the paper never blanks out
        and there is no flicker.  No faint ghost frames are emitted.
        """
        path = arm.path
        cumulative = arm.cumulative
        pen_up = arm.pen_up
        s = (max(0.0, min(float(arm.ink_distance),
                          float(cumulative[-1])))
             if cumulative is not None else 0.0)
        if s <= 1e-6 and not arm.completed and arm.latest_completed is not None:
            path, pen_up, cumulative = arm.latest_completed
            s = float(cumulative[-1])
        strips = self._strips_of(path, pen_up, s)
        if arm.mirrored:
            # The second robot has a 180-degree base mount.  Its ink must use
            # the same world-frame reflection as its physical pen tip.
            return [2.0 * CANVAS_CENTER - strip for strip in strips]
        return strips

    # -- publishing --------------------------------------------------------
    def _publish_command(self, arm, speed, effort):
        stamp = self.get_clock().now().to_msg()
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'base_link'
        world = arm.world_position()
        pose.pose.position.x = float(world[0])
        pose.pose.position.y = float(world[1])
        pose.pose.position.z = PAPER_Z
        pose.pose.orientation.z = math.sin(arm.actual[2] / 2.0)
        pose.pose.orientation.w = math.cos(arm.actual[2] / 2.0)
        self.pose_pub.publish(pose)

    def _publish_state(self):
        now = self.get_clock().now()
        stamp = now.to_msg()
        now_s = now.nanoseconds * 1e-9

        # Publish one coherent six-joint sample.  Separate three-joint messages
        # make robot_state_publisher render the two arms at different times.
        joints = JointState()
        joints.header.stamp = stamp
        for arm in self.arms:
            joints.name.extend(arm.joint_names)
            joints.position.extend(float(v) for v in arm.q_cmd)
            joints.velocity.extend(float(v) for v in arm.qd)
        self.joint_pub.publish(joints)
        self.joint_state_pub.publish(joints)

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

        # Opaque paper surface.  It hides the translucent paper link of the
        # RobotModel so that the coloured fill and the guide keep their
        # saturation instead of being blended into pale pastel tones.
        paper = Marker()
        paper.header.stamp = stamp
        paper.header.frame_id = 'base_link'
        paper.ns = 'paper'
        paper.id = 0
        paper.type = Marker.CUBE
        paper.action = Marker.ADD
        paper.pose.position.x = float(CANVAS_CENTER[0])
        paper.pose.position.y = float(CANVAS_CENTER[1])
        paper.pose.position.z = PAPER_Z
        paper.pose.orientation.w = 1.0
        paper.scale.x = float(self.size[0])
        paper.scale.y = float(self.size[1])
        paper.scale.z = 0.0001
        paper.color.r = 0.985
        paper.color.g = 0.985
        paper.color.b = 0.985
        paper.color.a = 1.0
        markers.markers.append(paper)

        # Filled silhouette next: it is the coloured shadow-puppet body and
        # must stay below the guide and the opaque ink.
        with self._lock:
            guide = self._latest_guide
            fill = self._latest_fill
        if fill is not None:
            fill.header.stamp = stamp
            markers.markers.append(fill)

        # Thin live guide: the current video frame.  It is always complete,
        # so the drawing reads as animation even between robot poses.
        for strip_index in range(MAX_GUIDE_STRIPS):
            strip = (guide[strip_index]
                     if strip_index < len(guide) else [])
            markers.markers.append(self._line_marker(
                stamp, 'guide', strip_index, strip, GUIDE_Z,
                GUIDE_COLOR, GUIDE_WIDTH))

        # Ink for each arm (opaque, no faint ghost frames).
        for index, arm in enumerate(self.arms):
            ink = self._drawn_ink(arm)
            z = INK_Z if not arm.mirrored else INK_Z_2
            for strip_index, strip in enumerate(ink[:MAX_INK_STRIPS]):
                markers.markers.append(self._line_marker(
                    stamp, f'ink_{arm.name}', strip_index, strip, z,
                    (0.03, 0.04, 0.07, 1.0), arm.ink_width))
            for strip_index in range(len(ink), MAX_INK_STRIPS):
                markers.markers.append(self._line_marker(
                    stamp, f'ink_{arm.name}', strip_index, [], z,
                    (0.0, 0.0, 0.0, 0.0), 0.005))

        # Target + tip for each arm.
        for index, arm in enumerate(self.arms):
            desired = Marker()
            desired.header.stamp = stamp
            desired.header.frame_id = 'base_link'
            desired.ns = f'target_{arm.name}'
            desired.id = 3 + index
            desired.type = Marker.SPHERE
            desired.action = Marker.ADD
            world = arm.world_position()
            desired.pose.position.x = float(arm.desired[0])
            desired.pose.position.y = float(arm.desired[1])
            if arm.mirrored:
                desired.pose.position.x = float(
                    2.0 * CANVAS_CENTER[0] - arm.desired[0])
                desired.pose.position.y = float(
                    2.0 * CANVAS_CENTER[1] - arm.desired[1])
            desired.pose.position.z = INK_Z + 0.012
            desired.pose.orientation.w = 1.0
            desired.scale.x = 0.014
            desired.scale.y = 0.014
            desired.scale.z = 0.014
            desired.color.r = 1.0 if not arm.mirrored else 0.2
            desired.color.g = 0.35 if not arm.mirrored else 0.2
            desired.color.b = 0.1 if not arm.mirrored else 0.9
            desired.color.a = 0.9
            markers.markers.append(desired)

            tip = Marker()
            tip.header.stamp = stamp
            tip.header.frame_id = 'base_link'
            tip.ns = f'tip_{arm.name}'
            tip.id = 4 + index
            tip.type = Marker.SPHERE
            tip.action = Marker.ADD
            tip.pose.position.x = float(world[0])
            tip.pose.position.y = float(world[1])
            tip.pose.position.z = INK_Z + 0.0025
            tip.pose.orientation.w = 1.0
            tip.scale.x = 0.013
            tip.scale.y = 0.013
            tip.scale.z = 0.013
            tip.color.r = 0.15 if not arm.mirrored else 0.2
            tip.color.g = 0.95 if not arm.mirrored else 0.2
            tip.color.b = 1.0 if not arm.mirrored else 0.9
            tip.color.a = 0.95
            markers.markers.append(tip)

        self.marker_pub.publish(markers)

    def _fill_marker(self, rectangles, width, height):
        """Build the TRIANGLE_LIST that fills the current silhouette.

        ``rectangles`` are pixel-edge rectangles from ``mask_to_rectangles``.
        They are mapped with the same fixed frame-to-paper transform as the
        contours, so the fill and the outline line up exactly.
        """
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.ns = 'fill'
        marker.id = 0
        marker.type = Marker.TRIANGLE_LIST
        marker.action = Marker.DELETE
        marker.pose.orientation.w = 1.0
        # Put the marker origin on the fill plane.  The paper is rendered as a
        # translucent RobotModel link; Ogre sorts transparent objects by their
        # origin, so a marker at z=0 would be drawn below the paper and washed
        # out.  The points stay relative to this pose.
        marker.pose.position.z = FILL_Z
        marker.scale.x = 1.0
        marker.scale.y = 1.0
        marker.scale.z = 1.0
        marker.color.r = FILL_COLOR[0]
        marker.color.g = FILL_COLOR[1]
        marker.color.b = FILL_COLOR[2]
        marker.color.a = FILL_COLOR[3]
        if len(rectangles) == 0:
            return marker

        x0, y0, x1, y1 = (rectangles[:, column].astype(float)
                          for column in range(4))
        corners = np.stack([
            np.stack([x0, y0], axis=1),
            np.stack([x1, y0], axis=1),
            np.stack([x1, y1], axis=1),
            np.stack([x0, y1], axis=1),
        ], axis=1).reshape(-1, 2)
        mapped, _ = image_to_world(
            corners, width, height, self.origin, self.size,
            pixel_centers=False)
        # Counter-clockwise when seen from above; face colours also let RViz
        # draw the fill unlit, so it keeps the same flat colour at any angle.
        triangles = mapped.reshape(-1, 4, 2)[:, [0, 2, 1, 0, 3, 2], :]
        vertices = triangles.reshape(-1, 2)

        marker.action = Marker.ADD
        for x, y in vertices:
            point = Point()
            point.x = float(x)
            point.y = float(y)
            point.z = 0.0
            marker.points.append(point)
        color = ColorRGBA()
        color.r = FILL_COLOR[0]
        color.g = FILL_COLOR[1]
        color.b = FILL_COLOR[2]
        color.a = 1.0
        for _ in range(len(vertices) // 3):
            marker.colors.append(color)
        return marker

    @staticmethod
    def _line_marker(stamp, namespace, marker_id, points, z, color, width):
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = 'base_link'
        marker.ns = namespace
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD if len(points) >= 2 else Marker.DELETE
        marker.pose.orientation.w = 1.0
        # See _fill_marker: the pose height is what makes transparent markers
        # sort above the translucent paper.
        marker.pose.position.z = z
        marker.scale.x = width
        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = color[3]
        for point in points:
            p = Point()
            p.x = float(point[0])
            p.y = float(point[1])
            p.z = 0.0
            marker.points.append(p)
        return marker

    def _downsample(self, points, maximum):
        if points is None or len(points) < 2:
            return []
        points = np.asarray(points, dtype=float)
        step = max(1, len(points) // maximum)
        reduced = points[::step]
        if reduced[-1] is not points[-1]:
            reduced = np.vstack([reduced, points[-1]])
        return reduced

    def _machine_state(self):
        if self.path is None:
            return 'IDLE'
        if self.approaching:
            return 'APPROACH'
        if self.completed:
            return 'HOLD' if self.hold_remaining > 0.0 else 'WAIT'
        return 'DRAWING'

    def _publish_telemetry(self):
        stamp = self.get_clock().now().to_msg()
        arm0 = self.arms[0]
        if self.approaching:
            error = 0.0
            travel = float(np.linalg.norm(
                self.desired[0:2] - arm0.actual[0:2]))
        else:
            error = float(np.linalg.norm(
                self.desired[0:2] - arm0.actual[0:2]))
            travel = 0.0
        arm_progress = []
        for arm in self.arms:
            if arm.cumulative is not None and arm.cumulative[-1] > 1e-6:
                arm_progress.append(min(
                    1.0, float(arm.ink_distance) / float(arm.cumulative[-1])))
            else:
                arm_progress.append(1.0 if arm.completed else 0.0)
        progress = (
            float(np.mean(arm_progress)) if arm_progress else 0.0)
        if self.completed:
            progress = 1.0

        payload = {
            'stamp': stamp.sec + stamp.nanosec * 1e-9,
            'machine_state': self._machine_state(),
            'joint_positions': [float(v) for v in arm0.q_cmd],
            'joint_velocities': [float(v) for v in arm0.qd],
            'joint_names': list(ALL_JOINT_NAMES),
            'tool': [float(v) for v in arm0.actual],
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
            'arm_count': self.arm_count,
            'trail': [[float(p[0]), float(p[1])]
                      for arm in self.arms
                      for strip in self._drawn_ink(arm)
                      for p in self._downsample(strip, 60)],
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

    def _clear_sheet(self):
        """Wipe the finished sheet so the next line-art drawing can start."""
        self.ink_distance = 0.0
        self.path = None
        self.cumulative = None
        self.profile = None
        self.completed = False
        self.approaching = False
        self.hold_remaining = 0.0
        self.last_tangent = None
        self.path_version += 1
        for arm in self.arms:
            arm.latest_completed = None
            arm.path = None
            arm.cumulative = None
            arm.profile = None
            arm.completed = False
            arm.approaching = False
            arm.hold_remaining = 0.0
            arm.last_tangent = None
            arm.ink_distance = 0.0
        with self._lock:
            self._pending_path = None
            self._pending_tracker = None
        self.get_logger().info('new sheet: ink cleared')

    def _on_reset(self, request, response):
        self.ink_distance = 0.0
        self.path = None
        self.cumulative = None
        self.profile = None
        self.completed = False
        self.approaching = False
        self.hold_remaining = 0.0
        self.last_tangent = None
        self.path_version += 1
        for arm in self.arms:
            arm.latest_completed = None
            arm.path = None
            arm.cumulative = None
            arm.profile = None
            arm.completed = False
            arm.approaching = False
            arm.hold_remaining = 0.0
            arm.last_tangent = None
            arm.ink_distance = 0.0
            arm.reset_to_center(self.damping, self.max_iterations,
                                self.orientation_weight)
        self.stroke_time = 0.0
        self.speed = 0.0
        self.lap_time = 0.0
        self.lap_distance = 0.0
        self.lap_count = 0
        self.desired = np.array(
            [0.0, 0.0, self.tool_angle])
        with self._lock:
            self._pending_path = None
            self._pending_tracker = None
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
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
