"""Continuous movement and reversal without motor or ROS dependencies."""

import numpy as np
import pytest

from arm_controller_pkg.modules.joint_path import JointPath, JointPathMotion


LIMITS = [(-1., 1.)] * 3
POINTS = [[.07, -.03, -.04], [.14, -.07, -.07], [.20, -.08, -.12]]
V_MAX, A_MAX = .25, .8


def make_motion(path):
    return JointPathMotion(path, V_MAX, A_MAX, 10., .001)


def test_joint_path_keeps_moving_at_waypoints_and_waits_for_measured_endpoint():
    motion = make_motion(JointPath([0.] * 3, POINTS, LIMITS))
    measured = [0.] * 3
    commands = []
    dt = .002
    for t in np.arange(0., motion.ends[-1] + .06, dt):
        command, done = motion.step(measured, t)
        commands.append(command)
        # Simulate a delayed encoder at the final point.
        if t < motion.ends[-1] - .12:
            measured = command
        assert not done
    velocities = np.diff(commands, axis=0) / dt
    accelerations = np.diff(velocities, axis=0) / dt
    assert np.max(np.abs(velocities)) <= V_MAX
    assert np.max(np.abs(accelerations)) <= A_MAX
    for boundary in motion.ends[:-1]:
        assert velocities[int(boundary / dt), 0] > .03
    assert np.allclose(np.sum(commands, axis=1), 0.)  # Fixed tool yaw.
    assert motion.step(POINTS[-1], t + dt)[1] is False
    assert motion.step(POINTS[-1], t + 2 * dt)[1] is False
    assert motion.step(POINTS[-1], t + 3 * dt)[1] is True


def test_pause_is_bounded_and_retrace_uses_exact_curve():
    path = JointPath([0.] * 3, POINTS, LIMITS)
    motion = make_motion(path)
    measured = [0.] * 3
    commands = []
    dt = .002
    for i in range(2500):
        t = i * dt
        measured, done = motion.step(measured, t, pause=i == 260)
        commands.append(measured)
        if done:
            break
    assert done and motion.pausing and motion.index < len(POINTS)
    assert motion.rate == 0 and 0.0 < motion.fraction < 1.0
    velocity = np.diff(commands, axis=0) / dt
    assert np.max(np.abs(velocity)) <= V_MAX
    assert np.max(np.abs(np.diff(velocity, axis=0))) / dt <= A_MAX
    reverse_path = path.reverse_prefix(motion.index, motion.fraction)
    for fraction in (.0, .25, .5, .75, 1.):
        assert np.allclose(reverse_path.sample(0, fraction),
                           path.sample(motion.index, motion.fraction * (1. - fraction)))
    reverse = make_motion(reverse_path)
    commands = []
    for i in range(2500):
        measured, done = reverse.step(measured, i * dt)
        commands.append(measured)
        if done:
            break
    assert done and np.allclose(commands[-1], [0.] * 3)
    velocity = np.diff(commands, axis=0) / dt
    assert np.max(np.abs(velocity)) <= V_MAX
    assert np.max(np.abs(np.diff(velocity, axis=0))) / dt <= A_MAX


def test_paths_outside_joint_limits_are_rejected():
    with pytest.raises(ValueError, match="within limits"):
        JointPath([0.] * 3, [[1.01, 0., 0.]], LIMITS)


@pytest.mark.parametrize("pause", [False, True])
def test_view_timing_keeps_certified_curve_and_bounds_motion(pause):
    path = JointPath([0.] * 3, [[.01, 0., 0.], *POINTS, [.08, .04, -.16]], LIMITS)
    baseline = make_motion(path)
    motion = JointPathMotion(path, V_MAX, A_MAX, 10., .001, view_timing=True)
    assert motion.ends[-1] < baseline.ends[-1]
    measured = [0.] * 3
    samples = []
    dt = .002
    for i in range(5000):
        measured, done = motion.step(measured, i * dt, pause=pause and i == 350)
        samples.append(measured)
        if motion.index < len(path.intervals):
            assert np.allclose(measured, path.sample(motion.index, motion.fraction))
        if done:
            break
    assert done
    speeds = np.diff(samples, axis=0) / dt
    assert np.max(np.abs(speeds)) <= V_MAX
    assert np.max(np.abs(np.diff(speeds, axis=0))) / dt <= A_MAX
    if pause:
        assert motion.rate == 0. and motion.index < len(path.intervals)
    else:
        assert np.allclose(samples[-1], path.controls[-1, -1])
