import numpy as np
import pytest

pytest.importorskip("toms_moveit_totg")

from arm_controller_pkg.modules.joint_path import JointPath, JointPathMotion
from arm_controller_pkg.modules.joint_startup import JointStartup
from arm_controller_pkg.modules.moveit_motion import (
    MoveItCurveMotion, MoveItWaypointMotion, moveit_tracking_step,
)


LIMITS = np.radians([[2, 178], [-103, 128], [-128, 128]])
# A recorded six-segment orbit with a tight turn in its first half.
VIEW = np.radians([
    [5.50, 110.78, -26.15], [9.74, 102.87, -22.86], [8.93, 101.29, -20.15],
    [8.31, 99.55, -16.84], [7.88, 97.63, -12.88], [7.63, 95.52, -8.28],
    [7.57, 93.24, -3.05],
])


def test_waypoint_uses_same_line_with_shorter_timing():
    start, target = np.radians([[35., 63., -9.], [4., 125., -40.]])
    args = ([target], LIMITS, .25, .8, .5, 20., .017)
    old, new = JointStartup(*args), MoveItWaypointMotion(*args)
    old.step(start, 0.)
    new.step(start, 0.)
    assert new.duration < 0.65 * old.duration
    measured = start
    for now in np.arange(.02, 20., .02):
        measured, done = new.step(measured, now)
        fraction = (measured[1] - start[1]) / (target[1] - start[1])
        np.testing.assert_allclose(measured, start + fraction * (target - start))
        if done:
            break
    assert done
    np.testing.assert_allclose(measured, target)


@pytest.mark.parametrize("request_pause", [False, True])
def test_view_keeps_certified_curve_and_limits(request_pause):
    args = (.25, .8, 20., .01)
    legacy = JointPathMotion(JointPath(VIEW[0], VIEW[1:], LIMITS), *args, view_timing=True)
    path = JointPath(VIEW[0], VIEW[1:], LIMITS, smooth=True)
    motion = MoveItCurveMotion(path, *args)
    assert motion.ends[-1] < legacy.ends[-1]
    dt = .005
    samples = []
    measured = VIEW[0]
    for now in np.arange(0., 20., dt):
        measured, done = motion.step(measured, now, request_pause and now >= 1.7)
        expected = (VIEW[-1] if motion.index == len(path.intervals)
                    else path.sample(motion.index, motion.fraction))
        np.testing.assert_allclose(measured, expected)
        samples.append(measured)
        if done:
            break
    assert done
    if request_pause:
        assert motion.pausing and motion.rate == 0.
        assert motion.index < len(path.intervals)
    else:
        np.testing.assert_allclose(measured, VIEW[-1])
    assert np.max(np.abs(np.diff(samples, axis=0))) / dt <= .25 + 1e-5
    assert np.max(np.abs(np.diff(samples, axis=0, n=2))) / dt**2 <= .8 + 1e-4


def test_tracking_retargets_with_bounded_acceleration_and_fixed_yaw():
    start = VIEW[0]
    target = start + np.array([.12, -.07, -.05])
    measured = start
    velocity = np.zeros(3)
    for _ in range(35):
        command, new_velocity = moveit_tracking_step(
            measured, velocity, target, start.sum(), LIMITS, .1, .25, .8,
        )
        assert np.max(np.abs(new_velocity - velocity)) <= .08 + 1e-8
        assert np.max(np.abs(new_velocity)) <= .25 + 1e-8
        assert command.sum() == pytest.approx(start.sum())
        measured, velocity = command, new_velocity
    np.testing.assert_allclose(measured, target, atol=.002)


def test_entry_moveit_preserves_yaw_and_retraces_the_executed_curve():
    start = np.radians([12., 116., -38.])
    points = start + np.radians([[1., -2., 1.], [2., -5., 3.], [2.5, -8., 5.5]])
    entry = JointPath(start, points, LIMITS, smooth=True)
    motion = MoveItCurveMotion(entry, .25, .8, 10., .01, split_for_speed=False)
    measured = start
    for t in np.arange(0., 10., .005):
        measured, done = motion.step(measured, t, t >= .35)
        assert np.sum(measured) == pytest.approx(np.sum(start))
        if done:
            break
    assert done and motion.pausing
    assert motion.index < len(entry.intervals)
    retrace = entry.reverse_prefix(motion.index, motion.fraction)
    np.testing.assert_allclose(retrace.controls[0, 0], measured)
    np.testing.assert_allclose(retrace.controls[-1, -1], start)
