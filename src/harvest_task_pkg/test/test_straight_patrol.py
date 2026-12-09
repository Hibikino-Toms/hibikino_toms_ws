import math
from types import SimpleNamespace

import pytest

from harvest_task_pkg.straight_patrol import StraightPatrol, motion_settings, resolve_motion_settings


def prepare(motion, pose=(0.0, 0.0, 0.0)):
    for step in range(7):
        motion.observe_odom(pose, True, step / 10)


def imu(rate, step):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="livox_frame",
                               stamp=SimpleNamespace(sec=10, nanosec=step * 50_000_000)),
        angular_velocity=SimpleNamespace(z=rate),
    )


def test_wait_project_onto_start_heading_and_reverse_only_after_stop():
    motion = StraightPatrol(5.0, 0.08, min_forward_command_m_s=0.04)
    heading = math.pi / 2
    prepare(motion, (1.0, 2.0, heading))
    assert motion.command(0.6, False) == (0.0, 0.0)
    assert motion.command(0.7, True) == (0.08, 0.0)

    motion.observe_odom((1.5, 6.0, heading), False, 0.8)
    assert motion.position == pytest.approx(4.0)
    assert motion.command(0.8, True)[0] > 0
    motion.observe_odom((1.5, 6.96, heading), False, 0.9)
    assert 0 < motion.command(0.9, True)[0] < 0.08
    motion.observe_odom((1.5, 7.0, heading), False, 1.0)
    assert motion.command(1.0, True) == (0.0, 0.0)
    assert motion.forward
    for step in range(11, 17):
        motion.observe_odom((1.5, 7.0, heading), True, step / 10)
        assert motion.command(step / 10, True) == (0.0, 0.0)
    assert not motion.forward
    assert motion.command(1.7, True)[0] < 0
    motion.observe_odom((1.5, 2.0, heading), False, 1.8)
    assert motion.command(1.8, True) == (0.0, 0.0)
    for step in range(19, 26):
        motion.observe_odom((1.5, 2.0, heading), True, step / 10)
        motion.command(step / 10, True)
    assert motion.forward
    assert motion.command(2.6, True)[0] > 0


def test_forward_slowdown_keeps_calibrated_command_until_braking():
    motion = StraightPatrol(5.0, 0.158)
    prepare(motion)
    assert motion.command(0.7, True)[0] == 0.158
    motion.observe_odom((4.94, 0.0, 0.0), False, 0.8)
    assert motion.command(0.8, True)[0] == 0.132
    motion.observe_odom((4.99, 0.0, 0.0), False, 0.9)
    assert motion.command(0.9, True) == (0.0, 0.0)


def test_reverse_first_stops_then_drives_forward_back_to_origin():
    motion = StraightPatrol(1.0, 0.158, start_direction=-1,
                            min_forward_command_m_s=0.13, min_reverse_command_m_s=0.14)
    heading = math.pi / 2
    prepare(motion, (1.0, 2.0, heading))
    assert motion.command(0.6, False) == (0.0, 0.0)
    assert motion.command(0.7, True) == (-0.158, 0.0)

    motion.observe_odom((1.1, 1.05, heading), False, 0.8)
    assert motion.position == pytest.approx(-0.95)
    assert motion.command(0.8, True)[0] == -0.14
    motion.observe_odom((1.1, 1.0, heading), False, 0.9)
    assert motion.command(0.9, True) == (0.0, 0.0)
    assert not motion.forward
    for step in range(10, 16):
        motion.observe_odom((1.1, 1.0, heading), True, step / 10)
        assert motion.command(step / 10, True) == (0.0, 0.0)

    assert motion.forward
    assert motion.command(1.6, True) == (0.158, 0.0)
    motion.observe_odom((1.1, 1.95, heading), False, 1.7)
    assert motion.command(1.7, True)[0] == 0.13
    motion.observe_odom((1.1, 2.0, heading), False, 1.8)
    assert motion.command(1.8, True) == (0.0, 0.0)
    for step in range(19, 25):
        motion.observe_odom((1.1, 2.0, heading), True, step / 10)
        assert motion.command(step / 10, True) == (0.0, 0.0)
    assert not motion.forward
    assert motion.command(2.5, True) == (-0.158, 0.0)
    assert motion.fault_reason is None


@pytest.mark.parametrize("floor,reaches_origin", [(0.04, False), (0.132, True)])
def test_reverse_finishes_above_a_motor_dead_zone(floor, reaches_origin):
    motion = StraightPatrol(1.0, 0.158, min_reverse_command_m_s=floor)
    prepare(motion)
    motion.forward = False
    position = 0.063
    measured_speed = 0.0
    for step in range(7, 38):
        now = step / 10
        motion.observe_odom((position, 0.0, 0.0), measured_speed == 0, now)
        command, _ = motion.command(now, True)
        measured_speed = 0.5 * command if command < -0.052 else 0.0
        position += measured_speed / 10
        if motion.forward:
            break
    assert motion.forward == reaches_origin
    assert motion.fault_reason is None
    if reaches_origin:
        assert 0 <= motion.position <= motion.tolerance
    else:
        assert motion.position == pytest.approx(0.063)
        assert command == pytest.approx(-0.0504)


@pytest.mark.parametrize("direction", [1, -1])
def test_long_guard_stop_preserves_leg_with_fresh_odometry(direction):
    motion = StraightPatrol(5.0, 0.08, start_direction=direction)
    prepare(motion)
    assert motion.command(0.7, True)[0] == direction * 0.08
    for step in range(8, 80):
        now = step / 10
        motion.observe_odom((direction * 0.25, 0.0, 0.0), True, now)
        assert motion.command(now, True)[0] == direction * 0.08
    assert motion.fault_reason is None
    motion.observe_odom((direction * 0.27, 0.0, 0.0), False, 8.0)
    assert motion.command(8.0, True)[0] == direction * 0.08


def test_missing_odometry_latches_even_when_it_returns_before_next_command():
    motion = StraightPatrol(5.0, 0.08)
    prepare(motion)
    assert motion.command(0.7, True)[0] > 0
    motion.observe_odom((1.0, 0.0, 0.0), False, 1.2)
    assert motion.command(1.2, True) == (0.0, 0.0)
    assert motion.fault_reason == "straight_odom_stale"


def test_harvest_pause_preserves_leg():
    motion = StraightPatrol(5.0, 0.08)
    prepare(motion)
    motion.forward = False
    motion.observe_odom((3.0, 0.0, 0.0), True, 0.7)
    assert motion.command(0.7, True)[0] < 0
    assert motion.command(0.8, False) == (0.0, 0.0)
    for step in range(9, 81):
        motion.observe_odom((3.0, 0.0, 0.0), True, step / 10)
    assert motion.command(8.0, True)[0] < 0
    assert motion.origin == (0.0, 0.0, 0.0)


def test_imu_bias_and_loss_switch_heading_source_without_resetting_angle():
    motion = StraightPatrol(5.0, 0.08)
    for step in range(14):
        now = step / 20
        motion.observe_odom((0.0, 0.0, 0.0), True, now)
        motion.observe_imu(imu(0.025, step), now)
    assert motion.bias == pytest.approx(0.025)

    motion.observe_imu(imu(0.125, 14), 0.7)
    motion.observe_odom((0.01, 0.0, 0.0), False, 0.7)
    gyro_heading = motion.heading
    assert motion.heading_source == "imu"
    assert gyro_heading > 0
    motion.observe_odom((0.02, 0.0, 0.1), False, 1.0)
    assert motion.heading_source == "odom"
    assert motion.heading == pytest.approx(gyro_heading + 0.1)
    assert motion.command(1.0, True)[1] < 0
    motion.observe_imu(imu(0.125, 19), 1.01)
    motion.observe_odom((0.03, 0.0, 0.12), False, 1.02)
    assert motion.heading_source == "imu"
    assert motion.heading == pytest.approx(gyro_heading + 0.12)


@pytest.mark.parametrize("distance,speed", [(0.0, 0.08), (float("nan"), 0.08), (5.0, 0.3), (5.0, 0.0)])
def test_invalid_settings_are_rejected(distance, speed):
    with pytest.raises(ValueError):
        motion_settings(distance, speed)


def test_motion_settings_use_patrol_yaml_with_optional_launch_overrides():
    patrol = {"navigation": {"straight_patrol": {
        "distance_m": 1.0, "speed_m_s": 0.158, "start_direction": -1,
        "min_forward_command_m_s": 0.13, "min_reverse_command_m_s": 0.14,
    }}}
    assert resolve_motion_settings(patrol) == (1.0, 0.158, 0.13, 0.14, -1)
    assert resolve_motion_settings(
        patrol, distance_override="0.5", speed_override="0.16",
        direction_override="1") == (0.5, 0.16, 0.13, 0.14, 1)
    assert resolve_motion_settings({"navigation": {}}) == (5.0, 0.158, 0.132, 0.132, 1)


@pytest.mark.parametrize("direction", [0, -2, True, -1.0, "backward"])
def test_invalid_start_direction_is_rejected(direction):
    with pytest.raises(ValueError, match="straight_start_direction"):
        StraightPatrol(1.0, 0.158, start_direction=direction)
