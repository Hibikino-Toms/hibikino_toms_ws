"""Odometry-based out-and-back motion shared by patrol and standalone modes."""

import math


DEFAULT_DISTANCE_M = 5.0
DEFAULT_SPEED_M_S = 0.158  # PWM 18; approximately 0.069 m/s on the calibration surface.
DEFAULT_START_DIRECTION = 1
DEFAULT_MIN_FORWARD_COMMAND_M_S = 0.132  # PWM 15; above the observed breakaway threshold.
DEFAULT_MIN_REVERSE_COMMAND_M_S = 0.132  # PWM 15 magnitude; provisional reverse floor.
MAX_SPEED_M_S = 0.217  # Command at the crawler converter's PWM limit.


def motion_settings(distance_m, speed_m_s):
    distance, speed = float(distance_m), float(speed_m_s)
    if not math.isfinite(distance) or distance <= 0:
        raise ValueError("straight_distance_m must be finite and positive")
    if not 0 < speed <= MAX_SPEED_M_S:
        raise ValueError(f"straight_speed_m_s must be in (0, {MAX_SPEED_M_S}]")
    return distance, speed


def command_floor(value, parameter):
    speed = float(value)
    if not 0 < speed <= MAX_SPEED_M_S:
        raise ValueError(f"{parameter} must be in (0, {MAX_SPEED_M_S}]")
    return speed


def parse_start_direction(value):
    if isinstance(value, str) and value.strip() in ("-1", "1", "+1"):
        return int(value)
    if type(value) is int and value in (-1, 1):
        return value
    raise ValueError("straight_start_direction must be 1 (forward first) or -1 (reverse first)")


def resolve_motion_settings(patrol, *, distance_override="", speed_override="", direction_override=""):
    navigation = patrol.get("navigation") if isinstance(patrol, dict) else None
    if not isinstance(navigation, dict):
        raise ValueError("patrol.navigation must be a mapping")
    settings = navigation.get("straight_patrol", {})
    if not isinstance(settings, dict):
        raise ValueError("patrol.navigation.straight_patrol must be a mapping")
    distance, speed = motion_settings(
        distance_override or str(settings.get("distance_m", DEFAULT_DISTANCE_M)),
        speed_override or str(settings.get("speed_m_s", DEFAULT_SPEED_M_S)),
    )
    forward_min = command_floor(str(settings.get(
        "min_forward_command_m_s", DEFAULT_MIN_FORWARD_COMMAND_M_S)), "min_forward_command_m_s")
    reverse_min = command_floor(str(settings.get(
        "min_reverse_command_m_s", DEFAULT_MIN_REVERSE_COMMAND_M_S)), "min_reverse_command_m_s")
    direction = parse_start_direction(
        direction_override if direction_override != "" else
        settings.get("start_direction", DEFAULT_START_DIRECTION))
    return distance, speed, forward_min, reverse_min, direction


class StraightPatrol:
    IMU_TIMEOUT_SEC = 0.25
    IMU_BIAS_WINDOW_SEC = 0.5

    def __init__(self, distance_m, speed_m_s, *, start_direction=DEFAULT_START_DIRECTION,
                 odom_timeout=0.5,
                 stop_confirm=0.5, stop_timeout=12.0,
                 min_forward_command_m_s=DEFAULT_MIN_FORWARD_COMMAND_M_S,
                 min_reverse_command_m_s=DEFAULT_MIN_REVERSE_COMMAND_M_S):
        self.distance, self.speed = motion_settings(distance_m, speed_m_s)
        self.start_direction = parse_start_direction(start_direction)
        self.min_forward_command = command_floor(min_forward_command_m_s, "min_forward_command_m_s")
        self.min_reverse_command = command_floor(min_reverse_command_m_s, "min_reverse_command_m_s")
        self.odom_timeout = odom_timeout
        self.stop_confirm = stop_confirm
        self.stop_timeout = stop_timeout
        self.tolerance = min(0.02, self.distance * 0.05)
        self.origin = None
        self.pose = None
        self.odom_at = None
        self.still_since = None
        self.forward = self.start_direction > 0
        self.position = 0.0
        self.heading = 0.0
        self.heading_source = "odom"
        self.fault_reason = None
        self.driving = False
        self.braking_since = None

        self.imu_at = None
        self.imu_stamp = None
        self.imu_rate = 0.0
        self.imu_angle = 0.0
        self.imu_epoch = 0
        self.imu_baseline = None
        self.bias = None
        self.bias_samples = []

    def odom_fresh(self, now):
        return self.odom_at is not None and now - self.odom_at < self.odom_timeout

    def stopped(self, now):
        return (self.odom_fresh(now) and self.still_since is not None
                and now - self.still_since >= self.stop_confirm)

    def observe_odom(self, pose, stopped, now):
        previous = self.pose
        if not self.odom_fresh(now):
            self.still_since = None
            if self.driving or self.braking_since is not None:
                self.fault_reason = self.fault_reason or "straight_odom_stale"
        self.pose, self.odom_at = pose, now
        if not stopped:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = now

        if self.origin is None:
            if self.stopped(now):
                self.origin = pose
            return

        x, y, yaw = pose
        x0, y0, yaw0 = self.origin
        self.position = (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0)
        delta = math.remainder(yaw - previous[2], math.tau)
        if self.bias is not None and now - self.imu_at < self.IMU_TIMEOUT_SEC:
            # Use the odometry increment at the handoff. Subsequent increments
            # come from the gyro, without resetting the current heading.
            if self.imu_baseline is not None and self.imu_baseline[0] == self.imu_epoch:
                delta = self.imu_angle - self.imu_baseline[1]
            self.imu_baseline = (self.imu_epoch, self.imu_angle)
            self.heading_source = "imu"
        else:
            self.imu_baseline = None
            self.heading_source = "odom"
        self.heading = math.remainder(self.heading + delta, math.tau)

    def observe_imu(self, msg, now):
        # The MID360 is mounted with its Z axis aligned to the crawler's Z axis.
        rate = msg.angular_velocity.z
        if msg.header.frame_id != "livox_frame" or not math.isfinite(rate):
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        recent = self.imu_at is not None and now - self.imu_at < self.IMU_TIMEOUT_SEC
        dt = stamp - self.imu_stamp if recent else 0.0
        if stamp <= 0 or (recent and dt <= 0):
            return
        if not 0 < dt < self.IMU_TIMEOUT_SEC:
            self.imu_epoch += 1
            self.bias_samples.clear()
        elif self.bias is not None:
            self.imu_angle += (0.5 * (self.imu_rate + rate) - self.bias) * dt
        self.imu_at, self.imu_stamp, self.imu_rate = now, stamp, rate

        if self.bias is None:
            if self.odom_fresh(now) and self.still_since is not None:
                self.bias_samples.append((stamp, rate))
                if stamp - self.bias_samples[0][0] >= self.IMU_BIAS_WINDOW_SEC:
                    self.bias = math.fsum(sample[1] for sample in self.bias_samples) / len(self.bias_samples)
                    self.bias_samples.clear()
            else:
                self.bias_samples.clear()

    def pause(self):
        self.driving = False
        self.braking_since = None

    def clear_fault(self):
        self.fault_reason = None
        self.pause()

    def command(self, now, permitted):
        if not permitted or self.origin is None or self.fault_reason:
            self.pause()
            return 0.0, 0.0
        if not self.odom_fresh(now):
            self.fault_reason = "straight_odom_stale"
            self.pause()
            return 0.0, 0.0

        sign = 1 if self.forward else -1
        target = self.start_direction * self.distance if sign == self.start_direction else 0.0
        remaining = sign * (target - self.position)
        if self.braking_since is not None or remaining <= self.tolerance:
            self.driving = False
            if self.braking_since is None:
                self.braking_since = now
            if self.stopped(now):
                self.braking_since = None
                if remaining <= self.tolerance:
                    self.forward = not self.forward
            elif now - self.braking_since > self.stop_timeout:
                self.fault_reason = "straight_stop_timeout"
            return 0.0, 0.0

        # Keep the command above the crawler's dead zone as it slows on each leg.
        floor = self.min_forward_command if self.forward else self.min_reverse_command
        speed = min(self.speed, max(floor, remaining * 0.8))
        max_yaw_rate = min(0.2, speed / 0.2)
        yaw_rate = max(-max_yaw_rate, min(max_yaw_rate, -1.5 * self.heading))
        self.driving = True
        return sign * speed, yaw_rate
