"""Kinematics, trajectory generation and estimation for the drawing arm.

This module contains plain numpy code only (no ROS dependencies) so that it
can be unit tested in isolation:

``PlanarArm``
    Forward kinematics, the analytic Jacobian and a damped least squares
    (Levenberg-Marquardt) inverse kinematics solver with joint limits and
    singularity damping -- the classic industrial manipulator recipe.
``TrapezoidalProfile``
    Time parameterised motion profile (constant acceleration / constant
    velocity / constant deceleration) used to turn a geometric path into a
    time law that respects velocity and acceleration limits.
``ConstantVelocityFilter``
    A small Kalman filter (state = position + velocity) that estimates the
    target position from noisy measurements, i.e. the "vision" part of the
    pipeline.
"""

import math

import numpy as np

# Joint limits of the arm (radians).
JOINT_LIMITS = (
    np.array([-2.9, -3.0, -3.5]),
    np.array([2.9, 3.0, 3.5]),
)


def wrap_to_pi(angle):
    """Wrap an angle to [-pi, pi)."""
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


class PlanarArm:
    """A three degree of freedom planar arm (shoulder, elbow, wrist)."""

    def __init__(self, link_lengths=(0.80, 0.70, 0.15)):
        self.l1, self.l2, self.l3 = (float(v) for v in link_lengths)
        self.max_reach = self.l1 + self.l2 + self.l3
        self.min_reach = abs(self.l1 - self.l2) - self.l3

    # -- kinematics --------------------------------------------------------
    def forward_kinematics(self, q):
        """Return the tool pose ``(x, y, phi)`` for the joint angles ``q``."""
        q = np.asarray(q, dtype=float)
        a1 = q[0]
        a2 = q[0] + q[1]
        a3 = q[0] + q[1] + q[2]
        x = self.l1 * np.cos(a1) + self.l2 * np.cos(a2) + self.l3 * np.cos(a3)
        y = self.l1 * np.sin(a1) + self.l2 * np.sin(a2) + self.l3 * np.sin(a3)
        return np.array([x, y, a3])

    def jacobian(self, q):
        """Analytic Jacobian ``d(x, y, phi) / dq``."""
        q = np.asarray(q, dtype=float)
        a1 = q[0]
        a2 = q[0] + q[1]
        a3 = q[0] + q[1] + q[2]
        jac = np.zeros((3, 3))
        jac[0, 0] = -self.l1 * np.sin(a1) - self.l2 * np.sin(a2) - self.l3 * np.sin(a3)
        jac[0, 1] = -self.l2 * np.sin(a2) - self.l3 * np.sin(a3)
        jac[0, 2] = -self.l3 * np.sin(a3)
        jac[1, 0] = self.l1 * np.cos(a1) + self.l2 * np.cos(a2) + self.l3 * np.cos(a3)
        jac[1, 1] = self.l2 * np.cos(a2) + self.l3 * np.cos(a3)
        jac[1, 2] = self.l3 * np.cos(a3)
        jac[2, :] = 1.0
        return jac

    def inverse_kinematics(self, q_init, target, damping=0.05, max_iter=25,
                           tolerance=1e-4, joint_limits=JOINT_LIMITS,
                           orientation_weight=1.0):
        """Damped least squares inverse kinematics.

        Args:
            q_init: initial joint configuration (warm start).
            target: desired tool pose ``(x, y, phi)``.
            damping: Levenberg-Marquardt damping factor; large values make
                the solver behave gracefully near singularities.
            max_iter: maximum number of iterations.
            tolerance: convergence threshold on the pose error [m].
            joint_limits: ``(lower, upper)`` joint limits.
            orientation_weight: relative weight of the tool orientation task.
                Values below one make the solver prefer the position over the
                orientation (classic task priority / weighting).

        Returns:
            ``(q, info)`` where info contains the number of iterations, the
            final residual and whether a joint limit was hit.
        """
        lower, upper = joint_limits
        q = np.clip(np.asarray(q_init, dtype=float).copy(), lower, upper)
        target = np.asarray(target, dtype=float)
        residual = np.linalg.norm(target - self.forward_kinematics(q))
        iterations = 0
        limited = False

        weights = np.diag([1.0, 1.0, float(orientation_weight)])

        for iterations in range(1, max_iter + 1):
            error = target - self.forward_kinematics(q)
            # The orientation is an angle: the error has to be wrapped, or
            # the solver would try to rotate the wrist by 2 * pi.
            error[2] = wrap_to_pi(error[2])
            residual = float(np.linalg.norm(error))
            weighted_error = weights @ error
            if float(np.linalg.norm(weighted_error)) < tolerance:
                break

            jac = self.jacobian(q)
            weighted_jac = weights @ jac
            # Damped least squares: dq = J^T (J J^T + lambda^2 I)^-1 * e
            jjt = weighted_jac @ weighted_jac.T + (damping ** 2) * np.eye(3)
            try:
                dq = weighted_jac.T @ np.linalg.solve(jjt, weighted_error)
            except np.linalg.LinAlgError:
                dq = weighted_jac.T @ np.linalg.pinv(jjt) @ weighted_error

            # Limit the step size so that the linearisation stays valid.
            max_step = 0.25
            norm = np.linalg.norm(dq)
            if norm > max_step:
                dq *= max_step / norm

            candidate = q + dq
            clipped = np.clip(candidate, lower, upper)
            if not np.allclose(candidate, clipped):
                limited = True
            q = clipped

        info = {
            'iterations': iterations,
            'residual': float(np.linalg.norm(
                target - self.forward_kinematics(q))),
            'limited': limited,
            'damping': float(damping),
        }
        residual = target - self.forward_kinematics(q)
        residual[2] = wrap_to_pi(residual[2])
        info['residual'] = float(np.linalg.norm(residual))
        return q, info

    # -- workspace ---------------------------------------------------------
    def analytic_ik(self, target, joint_limits=JOINT_LIMITS):
        """Closed form inverse kinematics of the 3R planar arm.

        The wrist is the only redundant part of the chain, so the position
        of the wrist joint is known (``target - l3 * tangent``) and the two
        link chain can be solved analytically.  Both elbow branches are
        returned; they are used as the starting points of the iterative
        solver, which turns the local damped least squares solver into a
        globally reliable one.

        Args:
            target: desired tool pose ``(x, y, phi)``.
            joint_limits: ``(lower, upper)`` joint limits.

        Returns:
            A list with zero, one or two joint configurations.
        """
        lower, upper = joint_limits
        target = np.asarray(target, dtype=float)
        x, y, phi = float(target[0]), float(target[1]), float(target[2])

        # The wrist (the origin of the last link).
        wx = x - self.l3 * math.cos(phi)
        wy = y - self.l3 * math.sin(phi)
        cosine = (
            (wx * wx + wy * wy) - self.l1 ** 2 - self.l2 ** 2
        ) / (2.0 * self.l1 * self.l2)
        if cosine < -1.0 or cosine > 1.0:
            return []  # unreachable

        elbow = math.acos(max(-1.0, min(1.0, cosine)))
        base = math.atan2(wy, wx)
        solutions = []
        for sign in (1.0, -1.0):
            angle = sign * elbow
            a1 = base - math.atan2(
                self.l2 * math.sin(angle),
                self.l1 + self.l2 * math.cos(angle))
            a2 = a1 + angle
            q = np.array([a1, angle, wrap_to_pi(phi - a2)])
            solutions.append(np.clip(q, lower, upper))
        return solutions

    def clamp_to_reach(self, point):
        """Clamp a ``(x, y)`` point into the reachable annulus."""
        point = np.asarray(point, dtype=float)
        radius = float(np.linalg.norm(point))
        if radius < 1e-9:
            return point
        max_r = self.max_reach * 0.98
        min_r = max(self.min_reach, 1e-3)
        if radius > max_r:
            return point * (max_r / radius)
        if radius < min_r:
            return point * (min_r / radius)
        return point


class TrapezoidalProfile:
    """Symmetric trapezoidal velocity profile for a path of given length.

    The profile starts at ``initial_velocity`` (which allows a motion to be
    resumed without stopping), accelerates to ``max_velocity``, cruises and
    finally decelerates to zero at the end of the path.  If the path is too
    short for the maximum velocity, a triangular profile is used instead.
    """

    def __init__(self, length, max_velocity, max_acceleration,
                 initial_velocity=0.0):
        self.length = float(length)
        self.max_velocity = float(max_velocity)
        self.max_acceleration = float(max_acceleration)
        self.initial_velocity = max(
            0.0, min(float(initial_velocity), self.max_velocity))
        self.accel_time = self.cruise_time = self.decel_time = 0.0
        self.total_time = 0.0
        self.peak_velocity = self.initial_velocity
        if self.length <= 0.0:
            return

        v0 = self.initial_velocity
        amax = self.max_acceleration
        vmax = self.max_velocity

        # Can the profile reach the maximum velocity?
        t_acc = (vmax - v0) / amax
        d_acc = v0 * t_acc + 0.5 * amax * t_acc ** 2
        t_dec = vmax / amax
        d_dec = 0.5 * vmax * t_dec

        if d_acc + d_dec <= self.length:
            # Trapezoidal profile: accelerate, cruise, decelerate.
            t_cruise = (self.length - d_acc - d_dec) / vmax
            self.accel_time = t_acc
            self.cruise_time = t_cruise
            self.decel_time = t_dec
            self.peak_velocity = vmax
        else:
            # Triangular profile: the peak velocity is reached exactly when
            # the deceleration starts.
            peak_squared = (2.0 * amax * self.length + v0 ** 2) / 2.0
            peak = math.sqrt(max(peak_squared, 0.0))
            peak = max(peak, v0)
            self.peak_velocity = peak
            self.accel_time = (peak - v0) / amax
            self.decel_time = peak / amax
            self.cruise_time = 0.0

        self.total_time = self.accel_time + self.cruise_time + self.decel_time
        self._accel_distance = (
            v0 * self.accel_time + 0.5 * amax * self.accel_time ** 2)

    def distance(self, t):
        """Traveled distance [m] at time ``t`` [s]."""
        if self.total_time <= 0.0:
            return 0.0
        t = max(0.0, min(self.total_time, float(t)))
        if t <= self.accel_time:
            return self.initial_velocity * t + 0.5 * self.max_acceleration * t * t
        s_acc = self._accel_distance
        if t <= self.accel_time + self.cruise_time:
            return s_acc + self.peak_velocity * (t - self.accel_time)
        s_cruise = s_acc + self.peak_velocity * self.cruise_time
        t_dec = t - self.accel_time - self.cruise_time
        return s_cruise + (
            self.peak_velocity * t_dec
            - 0.5 * self.max_acceleration * t_dec ** 2)

    def velocity(self, t):
        """Velocity [m/s] at time ``t`` [s]."""
        if self.total_time <= 0.0:
            return 0.0
        t = max(0.0, min(self.total_time, float(t)))
        if t <= self.accel_time:
            return self.initial_velocity + self.max_acceleration * t
        if t <= self.accel_time + self.cruise_time:
            return self.peak_velocity
        t_dec = t - self.accel_time - self.cruise_time
        return max(0.0, self.peak_velocity - self.max_acceleration * t_dec)


def image_to_world(points, width, height, origin, size, margin=0.90,
                   pixel_centers=True):
    """Map image pixels onto a fixed rectangle in the world XY plane.

    Image coordinates use the usual computer-vision convention: ``x`` grows
    to the right and ``y`` grows downwards.  The world/paper plane is viewed
    from above in RViz, where ``+Y`` points up.  The image is therefore
    flipped vertically; without this flip a drawing appears upside down.

    The image is uniformly scaled (never stretched) and centred inside the
    rectangle.  ``margin`` leaves a small border so that contours touching
    the source frame are still visible on the paper.

    ``pixel_centers`` selects whether the input coordinates are pixel centres
    (``True``, used by contours) or pixel edges (``False``, used by filled
    rectangles that span whole pixels).
    """
    points = np.asarray(points, dtype=float)
    width = float(width)
    height = float(height)
    origin = np.asarray(origin, dtype=float)
    size = np.asarray(size, dtype=float)
    if width <= 0.0 or height <= 0.0:
        raise ValueError('image dimensions must be positive')

    scale = min(size[0] / width, size[1] / height) * float(margin)
    offset = origin + (size - np.array([width, height]) * scale) / 2.0

    mapped = np.empty_like(points)
    shift = 0.5 if pixel_centers else 0.0
    # +0.5 maps the centre of each source pixel to the centre of its paper
    # cell; the Y flip makes the top of the image the +Y edge of the paper.
    mapped[:, 0] = offset[0] + (points[:, 0] + shift) * scale
    mapped[:, 1] = offset[1] + (height - points[:, 1] - shift) * scale
    return mapped, scale


def mask_to_rectangles(mask):
    """Decompose a binary mask into merged horizontal rectangles.

    The result is an ``(N, 4)`` integer array of ``(x0, y0, x1, y1)``
    half-open pixel-edge rectangles.  Identical runs in consecutive rows are
    merged vertically, which keeps the triangle count of a filled silhouette
    low without changing its shape.
    """
    mask = np.asarray(mask, dtype=bool)
    if mask.ndim != 2:
        raise ValueError('mask must be two-dimensional')
    height, width = mask.shape
    rectangles = []
    open_runs = {}
    for y in range(height):
        padded = np.concatenate(([False], mask[y], [False]))
        changes = np.diff(padded.astype(np.int8))
        starts = np.flatnonzero(changes == 1)
        ends = np.flatnonzero(changes == -1)
        current = {}
        for x0, x1 in zip(starts, ends):
            key = (int(x0), int(x1))
            current[key] = open_runs.get(key, y)
        for key, y0 in open_runs.items():
            if key not in current:
                rectangles.append((key[0], y0, key[1], y))
        open_runs = current
    for key, y0 in open_runs.items():
        rectangles.append((key[0], y0, key[1], height))
    if not rectangles:
        return np.zeros((0, 4), dtype=np.int32)
    return np.asarray(rectangles, dtype=np.int32)


def resample_polyline(points, count):
    """Resample a polyline into ``count`` points that are equally spaced."""
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[0] < 2:
        return points

    deltas = np.diff(points, axis=0)
    segment_lengths = np.linalg.norm(deltas, axis=1)
    cumulative = np.concatenate([[0.0], np.cumsum(segment_lengths)])
    total = cumulative[-1]
    if total <= 1e-9:
        return np.repeat(points[:1], count, axis=0)

    targets = np.linspace(0.0, total, count)
    out = np.empty((count, points.shape[1]), dtype=float)
    for axis in range(points.shape[1]):
        out[:, axis] = np.interp(targets, cumulative, points[:, axis])
    return out


class ConstantVelocityFilter:
    """Kalman filter estimating the 2D position and velocity of a target."""

    def __init__(self, process_noise=0.5, measurement_noise=0.002, dt=0.05):
        self.dt = float(dt)
        self.process_noise = float(process_noise)
        self.measurement_noise = float(measurement_noise)

        self.x = np.zeros(4)  # x, y, vx, vy
        self.P = np.eye(4) * 10.0
        self._F = np.array([
            [1.0, 0.0, self.dt, 0.0],
            [0.0, 1.0, 0.0, self.dt],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ])
        self._H = np.array([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
        ])
        self._Q = np.eye(4) * self.process_noise
        self._R = np.eye(2) * self.measurement_noise
        self.innovation = 0.0
        self.initialized = False

    def predict(self):
        """Time update."""
        self.x = self._F @ self.x
        self.P = self._F @ self.P @ self._F.T + self._Q

    def update(self, measurement):
        """Measurement update with a ``(x, y)`` observation."""
        z = np.asarray(measurement, dtype=float)
        if not self.initialized:
            self.x[0:2] = z
            self.initialized = True
            return self.x.copy()

        y = z - self._H @ self.x
        s = self._H @ self.P @ self._H.T + self._R
        try:
            gain = self.P @ self._H.T @ np.linalg.inv(s)
        except np.linalg.LinAlgError:
            gain = self.P @ self._H.T @ np.linalg.pinv(s)
        self.x = self.x + gain @ y
        identity = np.eye(4)
        self.P = (identity - gain @ self._H) @ self.P
        self.innovation = float(np.linalg.norm(y))
        return self.x.copy()

    @property
    def position(self):
        return self.x[0:2].copy()

    @property
    def velocity(self):
        return self.x[2:4].copy()

    @property
    def position_sigma(self):
        return float(np.sqrt(max(self.P[0, 0], 0.0)))
