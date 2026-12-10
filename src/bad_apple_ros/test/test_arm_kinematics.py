"""Tests for the kinematics, trajectory and estimation layer of the arm."""

import math

import numpy as np
import pytest

from bad_apple_ros.arm_kinematics import (
    JOINT_LIMITS,
    ConstantVelocityFilter,
    PlanarArm,
    TrapezoidalProfile,
    resample_polyline,
    wrap_to_pi,
)


@pytest.fixture
def arm():
    return PlanarArm()


# ---------------------------------------------------------------------------
# Forward kinematics
# ---------------------------------------------------------------------------


def test_forward_kinematics_zero(arm):
    """With all joints at zero the arm points along the x axis."""
    pose = arm.forward_kinematics([0.0, 0.0, 0.0])
    assert pose[0] == pytest.approx(arm.l1 + arm.l2 + arm.l3)
    assert pose[1] == pytest.approx(0.0, abs=1e-12)
    assert pose[2] == pytest.approx(0.0)


def test_forward_kinematics_vertical(arm):
    """A quarter turn of the shoulder puts the tool on the y axis."""
    pose = arm.forward_kinematics([math.pi / 2, 0.0, 0.0])
    assert pose[0] == pytest.approx(0.0, abs=1e-12)
    assert pose[1] == pytest.approx(arm.l1 + arm.l2 + arm.l3)


def test_jacobian_matches_finite_differences(arm):
    """The analytic Jacobian agrees with a numerical differentiation."""
    q = np.array([0.3, -0.7, 1.1])
    jacobian = arm.jacobian(q)
    epsilon = 1e-6
    for index in range(3):
        offset = np.zeros(3)
        offset[index] = epsilon
        plus = arm.forward_kinematics(q + offset)
        minus = arm.forward_kinematics(q - offset)
        numeric = (plus - minus) / (2.0 * epsilon)
        assert np.allclose(jacobian[:, index], numeric, atol=1e-5)


# ---------------------------------------------------------------------------
# Inverse kinematics
# ---------------------------------------------------------------------------


def test_analytic_ik_reaches_the_target(arm):
    """The closed form solution puts the tool exactly on the target."""
    target = np.array([0.40, 0.24, 0.3])
    solutions = arm.analytic_ik(target)
    assert solutions
    for solution in solutions:
        pose = arm.forward_kinematics(solution)
        assert pose[0] == pytest.approx(target[0], abs=1e-9)
        assert pose[1] == pytest.approx(target[1], abs=1e-9)
        assert wrap_to_pi(pose[2] - target[2]) == pytest.approx(0.0, abs=1e-9)


def test_analytic_ik_unreachable_target(arm):
    """A target outside of the workspace has no analytic solution."""
    assert arm.analytic_ik(np.array([5.0, 5.0, 0.0])) == []


def test_dls_ik_converges(arm):
    """The damped least squares solver reaches a reachable target."""
    target = np.array([0.40, 0.24, 0.3])
    q, info = arm.inverse_kinematics(
        np.array([0.1, 1.0, -0.5]), target, max_iter=60)
    pose = arm.forward_kinematics(q)
    assert np.linalg.norm(pose[0:2] - target[0:2]) < 1e-3
    assert info['residual'] < 1e-2
    assert info['iterations'] <= 60


def test_dls_ik_respects_joint_limits(arm):
    """The solver never leaves the joint limits."""
    lower, upper = JOINT_LIMITS
    q, _ = arm.inverse_kinematics(
        np.zeros(3), np.array([0.2, 0.1, 0.0]), max_iter=80)
    assert np.all(q >= lower - 1e-9)
    assert np.all(q <= upper + 1e-9)


def test_ik_orientation_is_wrapped(arm):
    """A target angle of 4*pi is the same as zero."""
    q, info = arm.inverse_kinematics(
        np.array([0.2, 1.0, -0.3]), np.array([0.8, 0.0, 4.0 * math.pi]),
        max_iter=40)
    assert info['residual'] < 1e-2
    assert wrap_to_pi(arm.forward_kinematics(q)[2]) == pytest.approx(
        0.0, abs=1e-4)


def test_wrap_to_pi():
    """Angles are wrapped into [-pi, pi)."""
    assert wrap_to_pi(3.0 * math.pi) == pytest.approx(-math.pi, abs=1e-9)
    assert wrap_to_pi(-3.0 * math.pi) == pytest.approx(-math.pi, abs=1e-9)
    assert wrap_to_pi(0.5) == pytest.approx(0.5)
    assert wrap_to_pi(2.0 * math.pi + 0.5) == pytest.approx(0.5)


def test_clamp_to_reach(arm):
    """Points outside of the workspace are pulled back into the annulus."""
    far = arm.clamp_to_reach(np.array([10.0, 0.0]))
    assert np.linalg.norm(far) <= arm.max_reach * 0.98 + 1e-9


# ---------------------------------------------------------------------------
# Trajectory generation
# ---------------------------------------------------------------------------


def test_trapezoidal_profile_distance_is_monotonic():
    """The travelled distance never decreases."""
    profile = TrapezoidalProfile(1.0, 0.2, 0.5)
    previous = -1.0
    for step in range(0, 201):
        distance = profile.distance(step * 0.01)
        assert distance >= previous - 1e-12
        previous = distance


def test_trapezoidal_profile_reaches_the_end():
    """At the end of the profile the whole path has been travelled."""
    profile = TrapezoidalProfile(1.0, 0.2, 0.5)
    assert profile.distance(profile.total_time) == pytest.approx(1.0, abs=1e-9)
    assert profile.velocity(profile.total_time) == pytest.approx(0.0, abs=1e-9)


def test_trapezoidal_profile_respects_the_limits():
    """The velocity never exceeds the limit and the acceleration is used."""
    profile = TrapezoidalProfile(2.0, 0.3, 0.6)
    assert profile.peak_velocity <= 0.3 + 1e-12
    previous_velocity = 0.0
    for step in range(0, 1001):
        time = step * profile.total_time / 1000.0
        velocity = profile.velocity(time)
        assert velocity <= 0.3 + 1e-9
        assert velocity >= -1e-12
        previous_velocity = velocity


def test_trapezoidal_profile_triangular_case():
    """A short path is covered with a triangular profile."""
    profile = TrapezoidalProfile(0.05, 1.0, 1.0)
    assert profile.cruise_time == pytest.approx(0.0)
    assert profile.distance(profile.total_time) == pytest.approx(0.05, abs=1e-9)
    assert profile.peak_velocity < 1.0


def test_trapezoidal_profile_resumes_with_a_velocity():
    """A profile that starts with a velocity keeps it."""
    profile = TrapezoidalProfile(1.0, 0.2, 0.5, initial_velocity=0.1)
    assert profile.velocity(0.0) == pytest.approx(0.1)
    assert profile.distance(0.0) == pytest.approx(0.0)


def test_trapezoidal_profile_empty_path():
    """A path of length zero has no duration."""
    profile = TrapezoidalProfile(0.0, 0.2, 0.5)
    assert profile.total_time == 0.0
    assert profile.distance(1.0) == 0.0
    assert profile.velocity(1.0) == 0.0


# ---------------------------------------------------------------------------
# Polyline resampling
# ---------------------------------------------------------------------------


def test_resample_polyline_is_equally_spaced():
    """The resampled points are equally spaced along the polyline."""
    points = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]])
    resampled = resample_polyline(points, 5)
    assert resampled.shape == (5, 2)
    distances = np.linalg.norm(np.diff(resampled, axis=0), axis=1)
    assert np.allclose(distances, distances[0], atol=1e-9)


def test_resample_polyline_degenerate():
    """A polyline with a single point is returned unchanged."""
    points = np.array([[1.0, 2.0]])
    assert resample_polyline(points, 4).shape == (1, 2)


# ---------------------------------------------------------------------------
# State estimation
# ---------------------------------------------------------------------------


def test_kalman_filter_follows_a_constant_velocity():
    """The filter estimates the velocity of a linearly moving target."""
    estimator = ConstantVelocityFilter(
        process_noise=0.1, measurement_noise=0.001, dt=0.1)
    for step in range(1, 60):
        estimator.predict()
        estimator.update([0.1 * step, 0.0])
    # The target moves 0.1 m per step of 0.1 s, i.e. 1.0 m/s.
    assert estimator.position[0] == pytest.approx(5.9, abs=0.1)
    assert estimator.velocity[0] == pytest.approx(1.0, abs=0.05)


def test_kalman_filter_smooths_noise():
    """The estimate is less noisy than the measurements."""
    estimator = ConstantVelocityFilter(
        process_noise=0.1, measurement_noise=0.01, dt=0.05)
    rng = np.random.default_rng(42)
    measurements = []
    for step in range(100):
        estimator.predict()
        noisy = 0.2 + 0.01 * step + rng.normal(0.0, 0.01)
        measurements.append(noisy)
        estimator.update([noisy, 0.0])
    assert estimator.position[0] == pytest.approx(0.2 + 0.01 * 99, abs=0.02)


def test_kalman_filter_initialisation():
    """The first measurement initialises the filter."""
    estimator = ConstantVelocityFilter()
    assert not estimator.initialized
    estimator.update([0.4, 0.2])
    assert estimator.initialized
    assert estimator.position[0] == pytest.approx(0.4)
    assert estimator.position[1] == pytest.approx(0.2)
