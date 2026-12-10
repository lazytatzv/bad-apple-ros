"""Bad Apple!! drawing arm.

A complete (if small) robot control pipeline that lets a real ROS 2 robot
arm draw the Bad Apple!! character:

1. **Perception** - the video frame is thresholded, the largest contour (the
   silhouette of the character) is extracted and resampled into a smooth
   reference path in the robot workspace.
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
    resample_polyline,
    wrap_to_pi,
)

JOINT_NAMES = ('shoulder_joint', 'elbow_joint', 'tool_joint')

# Height of the pen tip (the paper surface) and of the arm plane.
PAPER_Z = 0.244
ARM_Z = 0.320


def _angle_difference(a, b):
    """Signed difference ``a - b`` wrapped to [-pi, pi)."""
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


class BadAppleArm(Node):
    """Controls the drawing arm that traces the Bad Apple!! silhouette."""

    def __init__(self):
        super().__init__('bad_apple_arm')

        self.declare_parameter('workspace_origin', [0.22, 0.10])
        self.declare_parameter('workspace_size', [0.40, 0.32])
        self.declare_parameter('max_velocity', 0.12)
        self.declare_parameter('max_acceleration', 0.40)
        self.declare_parameter('joint_velocity_limit', 2.0)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('path_points', 240)
        self.declare_parameter('path_interval', 0.25)
        self.declare_parameter('orientation_weight', 0.35)
        self.declare_parameter('orientation_rate_limit', 3.0)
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
        self.path_points = int(self.get_parameter('path_points').value)
        self.path_interval = float(self.get_parameter('path_interval').value)
        self.orientation_weight = float(
            self.get_parameter('orientation_weight').value)
        self.orientation_rate_limit = float(
            self.get_parameter('orientation_rate_limit').value)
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
        self.trail = []
        self.ik_info = {'iterations': 0, 'residual': 0.0, 'limited': False}
        self.desired = np.zeros(3)
        self.actual = self.arm.forward_kinematics(self.q)
        self.last_tangent = None
        self.phi_reference = 0.0
        self.path_version = 0
        self.last_path_time = 0.0
        self.lap_count = 0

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

        mask = (gray < 128).astype(np.uint8)
        if mask.mean() > 0.6:
            # The frame is mostly dark: the character is the bright part.
            mask = (gray > 128).astype(np.uint8)
        mask = cv2.morphologyEx(
            mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))

        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not contours:
            return
        contour = max(contours, key=cv2.contourArea)
        if len(contour) < 8:
            return
        pixels = contour.reshape(-1, 2).astype(float)

        path = self._pixels_to_workspace(pixels)
        if path is None or len(path) < 4:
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

    def _pixels_to_workspace(self, pixels):
        """Map the contour into the robot workspace (meters)."""
        points = resample_polyline(pixels, self.path_points)
        if points.shape[0] < 2:
            return None

        # Smooth the (pixelated) contour.
        kernel = np.ones(5) / 5.0
        for axis in range(2):
            padded = np.pad(points[:, axis], 2, mode='edge')
            points[:, axis] = np.convolve(padded, kernel, mode='valid')

        min_xy = points.min(axis=0)
        max_xy = points.max(axis=0)
        extent = np.maximum(max_xy - min_xy, 1.0)
        scale = min(self.size[0] / extent[0], self.size[1] / extent[1])
        center = (min_xy + max_xy) / 2.0
        workspace_center = self.origin + self.size / 2.0
        mapped = (points - center) * scale + workspace_center
        return mapped

    # -- control -----------------------------------------------------------
    def _tick(self):
        dt = 1.0 / self.publish_rate
        now = self.get_clock().now().nanoseconds / 1e9

        with self._lock:
            pending = self._pending_path
            tracker_point = self._pending_tracker
            self._pending_path = None

        if tracker_point is not None:
            self.tracker.predict()
            self.tracker.update(tracker_point)

        # Adopt a fresh silhouette when one is available and the interval has
        # passed.  The new stroke starts at the point closest to the current
        # tool position, so the transition stays smooth.
        if pending is not None and (now - self.last_path_time) >= self.path_interval:
            self._start_stroke(pending)
            self.last_path_time = now

        if self.enabled and self.path is not None and self.profile is not None:
            self.stroke_time += dt
            self.lap_time += dt
            self.lap_distance += self.speed * dt
            perimeter = float(self.cumulative[-1])
            if perimeter > 1e-6 and self.lap_distance >= perimeter:
                # The contour has been closed: start the next lap.
                self.lap_count += 1
                self.lap_time = 0.0
                self.lap_distance = 0.0
                self._start_stroke(self.path, reanchor=False)
            self._follow_path(dt)
        else:
            self._publish_command(0.0, 0.0)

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

    def _start_stroke(self, path, reanchor=True):
        """Start a new stroke along ``path``."""
        if path is None or len(path) < 2:
            return
        if reanchor:
            path = self._orient_path(np.asarray(path, dtype=float))
            # Continue from the point that is closest to the current tool pose.
            index = int(np.argmin(
                np.linalg.norm(path - self.actual[0:2], axis=1)))
            path = np.vstack([path[index:], path[:index + 1]])
        else:
            path = np.asarray(path, dtype=float)

        self.path = path
        deltas = np.diff(path, axis=0)
        lengths = np.linalg.norm(deltas, axis=1)
        self.cumulative = np.concatenate([[0.0], np.cumsum(lengths)])
        total = float(self.cumulative[-1])
        if total <= 1e-6:
            return

        # The trapezoidal time law continues with the current tool speed.
        self.profile = TrapezoidalProfile(
            total,
            self.max_velocity,
            self.max_acceleration,
            initial_velocity=self.speed)
        self.stroke_time = 0.0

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

        # The tool orientation follows the path tangent, but the wrist is a
        # real joint with a limited range: the reference angle is therefore
        # rate limited, exactly like the orientation command of a real
        # controller.
        max_rate = self.orientation_rate_limit
        error = _angle_difference(tangent, self.phi_reference)
        self.phi_reference = wrap_to_pi(
            self.phi_reference
            + max(-max_rate * dt, min(max_rate * dt, error)))
        self.last_tangent = tangent
        self.desired = np.array(
            [point[0], point[1], self.phi_reference])
        target = self.desired.copy()

        # Weighted task: the position error dominates the orientation error.
        q_des, info = self._solve_ik(target)
        self.ik_info = info

        # Joint velocity limit (actuator constraint).
        max_step = self.joint_velocity_limit * dt
        delta = q_des - self.q_cmd
        norms = np.linalg.norm(delta)
        if norms > max_step:
            delta *= max_step / norms
        self.q_cmd = self.q_cmd + delta
        self.qd = delta / dt
        self.q = self.q_cmd.copy()
        self.actual = self.arm.forward_kinematics(self.q)

        # The ink trail: keep a point whenever the tool moved.
        if not self.trail or np.linalg.norm(
                self.actual[0:2] - self.trail[-1]) > 0.0015:
            self.trail.append(self.actual[0:2].copy())
            if len(self.trail) > 20000:
                del self.trail[:10000]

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
        # limit the orientation of the tool cannot follow the tangent of the
        # path any more -- the position has to win, because that is where
        # the pen draws.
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
        """Publish the planned path and the RViz markers."""
        stamp = self.get_clock().now().to_msg()

        if self.path is not None:
            path = Path()
            path.header.stamp = stamp
            path.header.frame_id = 'base_link'
            for point in self.path:
                pose = PoseStamped()
                pose.header.stamp = stamp
                pose.header.frame_id = 'base_link'
                pose.pose.position.x = float(point[0])
                pose.pose.position.y = float(point[1])
                pose.pose.position.z = PAPER_Z
                path.poses.append(pose)
            self.path_pub.publish(path)

        markers = MarkerArray()

        trail = Marker()
        trail.header.stamp = stamp
        trail.header.frame_id = 'base_link'
        trail.ns = 'ink'
        trail.id = 0
        trail.type = Marker.LINE_STRIP
        trail.action = Marker.ADD
        trail.pose.orientation.w = 1.0
        trail.scale.x = 0.010
        trail.color.r = 0.05
        trail.color.g = 0.05
        trail.color.b = 0.08
        trail.color.a = 1.0
        for point in self.trail:
            p = Point()
            p.x = float(point[0])
            p.y = float(point[1])
            p.z = PAPER_Z + 0.0005
            trail.points.append(p)
        markers.markers.append(trail)

        desired = Marker()
        desired.header.stamp = stamp
        desired.header.frame_id = 'base_link'
        desired.ns = 'target'
        desired.id = 1
        desired.type = Marker.SPHERE
        desired.action = Marker.ADD
        desired.pose.position.x = float(self.desired[0])
        desired.pose.position.y = float(self.desired[1])
        desired.pose.position.z = PAPER_Z + 0.01
        desired.pose.orientation.w = 1.0
        desired.scale.x = 0.02
        desired.scale.y = 0.02
        desired.scale.z = 0.02
        desired.color.r = 1.0
        desired.color.g = 0.25
        desired.color.b = 0.1
        desired.color.a = 1.0
        markers.markers.append(desired)

        self.marker_pub.publish(markers)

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

    def _publish_telemetry(self):
        """Publish the control telemetry as JSON."""
        stamp = self.get_clock().now().to_msg()
        error = float(np.linalg.norm(self.desired[0:2] - self.actual[0:2]))
        progress = 0.0
        if self.cumulative is not None and self.cumulative[-1] > 1e-6:
            progress = min(1.0, self.lap_distance / float(self.cumulative[-1]))

        payload = {
            'stamp': stamp.sec + stamp.nanosec * 1e-9,
            'joint_positions': [float(v) for v in self.q_cmd],
            'joint_velocities': [float(v) for v in self.qd],
            'joint_names': list(JOINT_NAMES),
            'tool': [float(v) for v in self.actual],
            'desired': [float(v) for v in self.desired],
            'error_mm': error * 1000.0,
            'progress': progress,
            'stroke_time': self.lap_time,
            'lap': self.lap_count + 1,
            'path_version': self.path_version,
            'path_length': float(self.cumulative[-1]) if self.cumulative is not None else 0.0,
            'path_points': int(self.path.shape[0]) if self.path is not None else 0,
            'path_bounds': ([float(v) for v in self.path.min(axis=0)]
                            + [float(v) for v in self.path.max(axis=0)])
            if self.path is not None else [0.0, 0.0, 0.0, 0.0],
            'trail': [[float(p[0]), float(p[1])]
                      for p in self._downsample(self.trail, 160)],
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
        self.trail = []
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
        self.stroke_time = 0.0
        self.speed = 0.0
        self.lap_time = 0.0
        self.lap_distance = 0.0
        self.last_tangent = None
        self.phi_reference = 0.0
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
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
