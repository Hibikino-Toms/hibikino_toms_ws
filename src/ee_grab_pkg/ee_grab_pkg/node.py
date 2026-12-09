"""Measured gripper control. U2D2 I/O is delegated to the arm-owned socket."""

import json
import math
import time
import uuid
from pathlib import Path
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String
from .transport import CorruptSyncRead, request, validate_angle_range


class Gripper(Node):
    def __init__(self):
        super().__init__("ee_grab")
        self.declare_parameter(
            "config_file",
            str(Path(get_package_share_directory("ee_grab_pkg")) / "config/grab.yaml"),
        )
        self.declare_parameter("backend", "sim")
        self.cfg = yaml.safe_load(
            Path(self.get_parameter("config_file").value).read_text()
        )
        self.cfg.setdefault("grasp_stable_sec", self.cfg["stable_sec"])
        self.cfg.setdefault("grasp_close_speed_deg_s", self.cfg["speed_deg_s"])
        self.cfg.setdefault("grasp_contact_speed_deg_s", self.cfg["grasp_close_speed_deg_s"])
        self.cfg.setdefault("maximum_following_error_deg", 10.0)
        self.cfg.setdefault("feedback_fault_timeout_sec", 5.0)
        self.cfg.setdefault("stall_backoff_deg", 0.0)
        self.cfg.setdefault("stall_backoff_speed_deg_s", min(5.0, self.cfg["speed_deg_s"]))
        self.cfg.setdefault("stall_release_current_ma", self.cfg["contact_current_ma"] / 2)
        self.cfg.setdefault("stall_release_confirm_sec", 0.5)
        self.command_lead_deg = self.cfg.get("command_lead_deg")
        # Accept existing standalone configuration files without these settings.
        self.cfg.setdefault(
            "retighten_low_current_ma", min(60.0, self.cfg["contact_current_ma"] / 2)
        )
        self.cfg.setdefault("retighten_open_drift_deg", 1.0)
        self.cfg.setdefault("retighten_confirm_sec", 0.3)
        self.cfg.setdefault("retighten_step_deg", 1.0)
        self.cfg.setdefault("retighten_speed_deg_s", 2.0)
        self.cfg.setdefault("retighten_max_steps", 2)
        for key in (
            "rate_hz",
            "command_timeout_sec",
            "move_timeout_sec",
            "arrival_deg",
            "maximum_following_error_deg",
            "feedback_fault_timeout_sec",
            "stable_sec",
            "grasp_stable_sec",
            "speed_deg_s",
            "grasp_close_speed_deg_s",
            "grasp_contact_speed_deg_s",
            "acceleration_deg_s2",
            "contact_current_ma",
            "maximum_current_ma",
            "maximum_current_duration_sec",
            "contact_confirm_sec",
            "retighten_low_current_ma",
            "retighten_open_drift_deg",
            "retighten_confirm_sec",
            "retighten_step_deg",
            "retighten_speed_deg_s",
            "stall_sec",
            "stall_backoff_speed_deg_s",
            "stall_release_current_ma",
            "stall_release_confirm_sec",
        ):
            if not math.isfinite(float(self.cfg[key])) or self.cfg[key] <= 0:
                raise ValueError("invalid " + key)
        if not self.cfg["contact_current_ma"] < self.cfg["maximum_current_ma"] <= 500:
            raise ValueError("invalid current thresholds")
        if (not 0 <= self.cfg["stall_backoff_deg"] <= 10
                or self.cfg["stall_release_current_ma"] >= self.cfg["contact_current_ma"]
                or self.cfg["stall_backoff_speed_deg_s"] > self.cfg["speed_deg_s"]):
            raise ValueError("invalid EE stall recovery limits")
        if self.cfg["retighten_low_current_ma"] >= self.cfg["contact_current_ma"]:
            raise ValueError("retighten_low_current_ma must be below contact_current_ma")
        steps = self.cfg["retighten_max_steps"]
        if type(steps) is not int or steps < 0:
            raise ValueError("retighten_max_steps must be a nonnegative integer")
        if self.cfg["speed_deg_s"] > 20:
            raise ValueError("EE velocity exceeds commissioning bound")
        if self.cfg["grasp_close_speed_deg_s"] > self.cfg["speed_deg_s"]:
            raise ValueError("grasp close speed exceeds the EE speed limit")
        if self.cfg["grasp_contact_speed_deg_s"] > self.cfg["grasp_close_speed_deg_s"]:
            raise ValueError("grasp contact speed exceeds the close speed")
        if self.command_lead_deg is not None and not (
            self.cfg["arrival_deg"] < self.command_lead_deg < self.cfg["maximum_following_error_deg"]
        ):
            raise ValueError("command lead must be between arrival tolerance and following error")
        self.limits = np.asarray(
            [
                validate_angle_range(ident, self.cfg[f"{axis}_limits_deg"])
                for ident, axis in enumerate(("roll", "right", "left"), start=2)
            ]
        )
        self.initial = np.asarray(self.cfg["initial_deg"], float)
        if not self.valid_goal(self.initial):
            raise ValueError("EE initial_deg outside configured limits")
        if self.get_parameter("backend").value not in ("sim", "shared"):
            raise ValueError("backend must be sim or shared")
        self.sim = self.get_parameter("backend").value == "sim"
        self.measured_valid = self.sim
        self.measurement_stamp = None
        self.sync_read_lost_at = None
        self.owner = uuid.uuid4().hex
        self.boot_time = self.get_clock().now().nanoseconds / 1e9
        self.last_stop_stamp = self.boot_time
        self.enabled = False
        self.transport_may_be_enabled = False
        self.hold_feedback_pending = False
        self.fault = None
        self.stall_direction = None
        self.stall_backoff_target = None
        self.requires_reenable = False
        self.command = None
        self.token = None
        self.done = False
        self.position = self.initial.copy()
        self.velocity = np.zeros(3)
        self.goal = self.position.copy()
        self.grasp_stalled = False
        self.grasp_rolling = False
        self.reset_finger_hold()
        self.overload_since = None
        self.stable_since = None
        self.last = time.monotonic()
        self.progress_time = self.last
        self.progress_position = self.position.copy()
        self.current = np.zeros(3)
        self.reason = "waiting_for_explicit_enable"
        self.pub = self.create_publisher(String, "/ee_grab/state", 1)
        self.create_subscription(String, "/ee_grab/command", self.receive, 1)
        self.create_subscription(
            String,
            "/patrol/key",
            lambda m: self.stop("operator_stop") if m.data == " " else None,
            1,
        )
        self.timer = self.create_timer(1 / self.cfg["rate_hz"], self.tick)

    def reset_finger_hold(self):
        self.contact = np.zeros(3, bool)
        self.contact_since = [None] * 3
        self.contact_position = [None] * 3
        self.hold_target = [None] * 3
        self.slip_since = [None] * 3
        self.retighten_steps = [0] * 3

    def stop(self, reason):
        self.last_stop_stamp = self.get_clock().now().nanoseconds / 1e9
        if not self.sim and (self.enabled or self.transport_may_be_enabled):
            try:
                request(self.cfg["socket"], "stop", owner=self.owner)
                self.transport_may_be_enabled = False
            except (OSError, CorruptSyncRead) as exc:
                self.hold_feedback_pending = True
                self.get_logger().warning(f"EE stop awaiting fresh feedback: {exc}")
            except (ValueError, RuntimeError) as exc:
                self.fault = "stop communication failed: " + str(exc)
                self.stall_direction = None
        if self.stall_backoff_target is not None:
            self.stall_direction = None
            self.stall_backoff_target = None
        self.enabled = False
        self.done = False
        self.velocity[:] = 0
        self.command = None
        self.reset_finger_hold()
        self.reason = reason

    def valid_goal(self, goal):
        return (goal.shape == (3,) and np.isfinite(goal).all()
                and np.all(goal >= self.limits[:, 0]) and np.all(goal <= self.limits[:, 1]))

    def receive(self, msg):
        try:
            d = json.loads(msg.data)
            stamp = float(d["stamp"])
            if (
                not self.last_stop_stamp
                < stamp
                <= self.get_clock().now().nanoseconds / 1e9 + 0.05
            ):
                return
            if (
                self.get_clock().now().nanoseconds / 1e9 - stamp
                > self.cfg["command_timeout_sec"]
            ):
                return
            if d["op"] == "stop":
                self.stop("explicit_stop")
                return
            if d.get("ee_boot") != self.owner:
                return
            if self.hold_feedback_pending:
                return
            if d["op"] == "recover_stall":
                if (self.stall_direction is not None and isinstance(d.get("token"), str)
                        and (self.stall_backoff_target is None or d["token"] == self.token)):
                    if self.stall_backoff_target is None:
                        if not self.measured_valid or not self.valid_goal(self.position):
                            return
                        self.token = d["token"]
                        self.done = False
                        self.started = time.monotonic()
                        self.stable_since = None
                        self.stall_backoff_target = np.clip(
                            self.position + self.stall_direction * self.cfg["stall_backoff_deg"],
                            self.limits[:, 0], self.limits[:, 1],
                        )
                        affected = self.stall_direction != 0
                        if np.any(abs(self.position - self.stall_backoff_target)[affected]
                                  <= self.cfg["arrival_deg"]):
                            self.stall_direction = self.stall_backoff_target = None
                            self.fault = "EE backoff has insufficient travel within angle limits"
                            return
                    self.command = (d, time.monotonic())
                return
            if self.fault:
                return
            if d["op"] not in ("enable", "move", "grasp", "home") or not isinstance(
                d["token"], str
            ):
                raise ValueError("invalid gripper operation/token")
            if (
                self.command
                and self.command[0]["token"] == d["token"]
                and self.command[0]["op"] != d["op"]
            ):
                raise ValueError("operation changed for same token")
            if d["op"] in ("move", "grasp"):
                goal = np.asarray(d["degrees"], float)
                if not self.valid_goal(goal):
                    raise ValueError("gripper target outside configured limits")
                if (
                    d["op"] == "grasp"
                    and not self.sim
                    and not self.cfg["force_calibration_valid"]
                ):
                    raise ValueError("contact current requires dummy-fruit calibration")
                if d["op"] == "grasp" and self.command and d["token"] == self.token:
                    previous = self.command[0]["degrees"]
                    if list(d["degrees"][1:]) != list(previous[1:]):
                        raise ValueError("cannot change finger targets within a grasp")
                    if goal[0] != previous[0]:
                        if not (self.enabled and self.done and all(self.contact[1:])):
                            raise ValueError("roll during grasp requires confirmed bilateral contact")
                        # Keep the contact angles and retightening history. Only
                        # restart arrival and progress monitoring for the roll.
                        self.done = False
                        self.grasp_rolling = True
                        self.stable_since = None
                        self.started = self.progress_time = time.monotonic()
                        self.progress_position = self.position.copy()
            if d["token"] != self.token:
                self.token = d["token"]
                self.done = False
                self.stable_since = None
                self.started = time.monotonic()
                self.reset_finger_hold()
                self.grasp_stalled = False
                self.grasp_rolling = False
                self.progress_time = self.started
                self.progress_position = self.position.copy()
            self.command = (d, time.monotonic())
        except (ValueError, KeyError, TypeError) as exc:
            self.fault = str(exc)
            self.stop(self.fault)

    def grasp_targets(self, target, now):
        for i in (1, 2):
            if self.contact[i]:
                continue
            if abs(self.current[i]) < self.cfg["contact_current_ma"]:
                self.contact_since[i] = None
                continue
            if self.contact_since[i] is None:
                self.contact_since[i] = now
            if now - self.contact_since[i] >= self.cfg["contact_confirm_sec"]:
                self.contact[i] = True
                self.contact_position[i] = float(self.position[i])
                self.hold_target[i] = float(self.goal[i])
                self.velocity[i] = 0.0

        bilateral = self.contact[1] and self.contact[2]
        for i, close_sign in ((1, 1), (2, -1)):
            hold = self.hold_target[i]
            if hold is None:
                continue
            # Compare with the measured contact angle, not the commanded
            # angle (which already includes the position error under load).
            drift = close_sign * (self.contact_position[i] - self.position[i])
            slipping = (
                bilateral and drift >= self.cfg["retighten_open_drift_deg"]
                and abs(self.current[i]) < self.cfg["retighten_low_current_ma"]
                and self.retighten_steps[i] < self.cfg["retighten_max_steps"]
                and abs(self.goal[i] - hold) < 1e-6
                and close_sign * (target[i] - hold) > 1e-6
            )
            if not slipping:
                self.slip_since[i] = None
            elif self.slip_since[i] is None:
                self.slip_since[i] = now
            elif now - self.slip_since[i] >= self.cfg["retighten_confirm_sec"]:
                remaining = close_sign * (target[i] - hold)
                hold += close_sign * min(self.cfg["retighten_step_deg"], remaining)
                self.hold_target[i] = hold
                self.retighten_steps[i] += 1
                self.slip_since[i] = None
            target[i] = hold

    def tick(self):
        now = time.monotonic()
        dt = min(0.1, now - self.last)
        self.last = now
        try:
            if not self.sim:
                try:
                    sample = request(self.cfg["socket"], "sample")
                except OSError as exc:
                    raise CorruptSyncRead("EE telemetry request interrupted: " + str(exc)) from exc
                if sample["fault"]:
                    raise RuntimeError(sample["fault"])
                axes = sample["axes"]
                self.position = np.array([v["degree"] for v in axes])
                self.current = np.array([v["current_ma"] for v in axes])
                if (self.position.shape != (3,) or not np.isfinite(self.position).all()
                        or np.any((self.position < 0) | (self.position >= 360))
                        or self.current.shape != (3,) or not np.isfinite(self.current).all()):
                    raise RuntimeError("invalid EE position/current sample")
                if self.hold_feedback_pending or sample.get("hold_feedback_pending"):
                    self.hold_feedback_pending = True
                    if self.fault:
                        raise RuntimeError(self.fault)
                    if np.any(abs(self.current) > self.cfg["maximum_current_ma"]):
                        raise RuntimeError("EE overcurrent while recovering measured hold")
                    self.stop("EE communication interrupted; waiting for measured hold")
                    if self.fault:
                        raise RuntimeError(self.fault)
                    try:
                        held = request(self.cfg["socket"], "recover_hold", owner=self.owner)
                    except OSError as exc:
                        raise CorruptSyncRead(str(exc)) from exc
                    if held.get("held") is not True:
                        raise RuntimeError("EE measured hold did not acknowledge")
                    self.transport_may_be_enabled = False
                    self.hold_feedback_pending = False
                    self.requires_reenable = True
                    self.reason = "EE feedback recovered; measured position held"
                    self.get_logger().info(self.reason)
                if sample.get("watchdog_held") and self.enabled:
                    self.stop("EE transport watchdog held measured angles")
                    self.requires_reenable = True
                following_error = abs(self.position - self.goal)
                if self.enabled and np.max(following_error) > self.cfg["maximum_following_error_deg"]:
                    axis = int(np.argmax(following_error))
                    raise RuntimeError(
                        f"gripper following error: ID{axis + 2} measured={self.position[axis]:.1f}deg "
                        f"command={self.goal[axis]:.1f}deg error={following_error[axis]:.1f}deg"
                    )
                self.measured_valid = True
                self.measurement_stamp = self.get_clock().now().nanoseconds / 1e9
                if self.sync_read_lost_at is not None:
                    if self.overload_since is not None and (
                        np.any(abs(self.current) > self.cfg["maximum_current_ma"])
                        and now - self.overload_since > self.cfg["maximum_current_duration_sec"]
                    ):
                        raise RuntimeError("persistent gripper overcurrent")
                    # A recovered read must not relax fingers already holding a fruit.
                    self.goal[~self.contact] = self.position[~self.contact]
                    self.velocity[:] = 0
                    self.progress_position = self.position.copy()
                    self.progress_time = now
                elif sample.get("sync_read_retries"):
                    self.get_logger().warning(
                        "EE read recovered with fresh position, current and hardware status "
                        f"after {sample['sync_read_retries']} retries: "
                        f"{sample.get('read_retry_reason', '')}",
                        throttle_duration_sec=2.0,
                    )
            if (
                self.command
                and now - self.command[1] > self.cfg["command_timeout_sec"]
            ):
                if self.command[0]["op"] == "home":
                    raise RuntimeError("EE homing command lease expired")
                if self.command[0]["op"] == "recover_stall":
                    raise RuntimeError("EE stall recovery command lease expired")
                self.stop("command_expired")
                self.requires_reenable = True
            if self.command and self.command[0]["op"] == "recover_stall":
                self.back_off_stall(now, dt)
            elif self.command:
                d = self.command[0]
                if d["op"] == "enable" and not self.enabled:
                    if not self.measured_valid:
                        raise RuntimeError("fresh EE position required before enabling")
                    self.goal = self.position.copy()
                    if not self.sim:
                        profile = {}
                        if "profile_acceleration_deg_s2" in self.cfg:
                            profile["profile_acceleration_deg_s2"] = self.cfg["profile_acceleration_deg_s2"]
                        # The server can enable torque before its reply arrives.
                        self.transport_may_be_enabled = True
                        hold = request(
                            self.cfg["socket"],
                            "enable",
                            owner=self.owner,
                            current_cap_ma=self.cfg["maximum_current_ma"],
                            speed_deg_s=self.cfg["speed_deg_s"],
                            **profile,
                        )
                        self.goal = np.asarray(hold["degrees"], float)
                    self.enabled = True
                    self.requires_reenable = False
                    self.done = True
                    self.reason = "enabled_at_measured_position"
                    # Enabling performs several synchronous U2D2 transactions.
                    # Start the command lease after that work finishes, so an
                    # immediately queued move is not rejected as expired.
                    self.started = self.progress_time = time.monotonic()
                    self.progress_position = self.position.copy()
                    self.command = (d, self.started)
                elif d["op"] != "enable":
                    if not self.enabled:
                        raise RuntimeError("gripper disabled")
                    target = (
                        self.initial.copy() if d["op"] == "home"
                        else np.array(d["degrees"], float)
                    )
                    speed = np.full(3, self.cfg["speed_deg_s"], dtype=float)
                    if d["op"] == "grasp":
                        self.grasp_targets(target, now)
                        speed[1:] = self.cfg["grasp_close_speed_deg_s"]
                        for finger in (1, 2):
                            if self.contact_since[finger] is not None:
                                speed[finger] = self.cfg["grasp_contact_speed_deg_s"]
                                self.velocity[finger] = np.clip(
                                    self.velocity[finger], -speed[finger], speed[finger]
                                )
                        speed[self.contact] = min(
                            self.cfg["grasp_close_speed_deg_s"],
                            self.cfg["retighten_speed_deg_s"],
                        )
                    desired = np.clip(
                        (target - self.goal) / max(dt, 0.001),
                        -speed, speed,
                    )
                    self.velocity += np.clip(
                        desired - self.velocity,
                        -self.cfg["acceleration_deg_s2"] * dt,
                        self.cfg["acceleration_deg_s2"] * dt,
                    )
                    delta = target - self.goal
                    direction = np.sign(delta)
                    step = np.minimum(abs(self.velocity) * dt, abs(delta))
                    if self.command_lead_deg is not None:
                        # Let a lagging axis catch up without backing off a loaded
                        # finger or increasing the following-error stop threshold.
                        room = self.command_lead_deg - direction * (self.goal - self.position)
                        step = np.minimum(step, np.maximum(room, 0.0))
                    self.goal += direction * step
                    if self.sim:
                        self.position = self.goal.copy()
                        if d["op"] == "grasp":
                            self.current = np.where(
                                abs(target - self.position) < 2,
                                self.cfg["contact_current_ma"] + 20.0,
                                0.0,
                            )
                    arrived = bool(
                        np.all(abs(target - self.position) <= self.cfg["arrival_deg"])
                    )
                    if d["op"] == "home":
                        arrived = arrived and self.valid_goal(self.position)
                    if d["op"] == "grasp":
                        # A grasp attempt has two measured outcomes. Bilateral
                        # current contact is a grasp estimate; reaching the
                        # commanded closed angles without that contact is a
                        # no-contact result for the supervisor to retry.
                        fingers_at_target = all(
                            self.contact[i]
                            or abs(target[i] - self.position[i]) <= self.cfg["arrival_deg"]
                            for i in (1, 2)
                        )
                        roll_arrived = abs(target[0] - self.position[0]) <= self.cfg["arrival_deg"]
                        arrived = bool(roll_arrived and (
                            (self.contact[1] and self.contact[2])
                            or fingers_at_target
                            or self.grasp_stalled
                        ))
                    self.stable_since = (self.stable_since or now) if arrived else None
                    stable_duration = (
                        self.cfg["grasp_stable_sec"]
                        if d["op"] == "grasp" and not self.grasp_rolling else self.cfg["stable_sec"]
                    )
                    self.done = bool(
                        self.stable_since
                        and now - self.stable_since >= stable_duration
                    )
                    self.reason = (
                        "grasp_estimated"
                        if self.done and d["op"] == "grasp"
                        and self.contact[1] and self.contact[2]
                        else "grasp_no_contact"
                        if self.done and d["op"] == "grasp"
                        else "arrived" if self.done
                        else "homing" if d["op"] == "home" else "moving"
                    )
                    if (
                        not self.done
                        and now - self.started > self.cfg["move_timeout_sec"]
                    ):
                        raise RuntimeError("gripper motion timeout")
                    if (
                        not self.sim
                        and not self.done
                        and now - self.progress_time >= self.cfg["stall_sec"]
                    ):
                        moving = abs(target - self.position) > self.cfg["arrival_deg"]
                        stalled = (
                            moving
                            & (abs(self.position - self.progress_position) < 0.2)
                            & ~self.contact
                        )
                        if np.any(stalled):
                            if d["op"] == "grasp" and not stalled[0]:
                                # A stalled close with no measured load is a
                                # bounded retry outcome, not a successful grip.
                                # Current caps and persistent-overcurrent
                                # protection below remain active.
                                self.grasp_stalled = True
                                self.done = True
                                self.reason = "grasp_no_contact_stalled"
                            else:
                                if (self.cfg["stall_backoff_deg"] > 0
                                        and np.all(abs(self.current) <= self.cfg["maximum_current_ma"])):
                                    self.stall_direction = np.where(
                                        stalled, -np.sign(target - self.position), 0.0
                                    )
                                raise RuntimeError("gripper roll stalled" if stalled[0] else "gripper stalled")
                        self.progress_position = self.position.copy()
                        self.progress_time = now
                if self.enabled and not self.sim:
                    if d["op"] == "enable":
                        # The enable operation already seeded a measured hold.
                        request(self.cfg["socket"], "keepalive", owner=self.owner)
                    elif d["op"] == "home":
                        accepted = request(
                            self.cfg["socket"], "home_step", owner=self.owner,
                            degrees=self.goal.tolist(), home_degrees=self.initial.tolist(),
                        )
                        self.goal = np.asarray(accepted["degrees"], float)
                    else:
                        request(self.cfg["socket"], "move", owner=self.owner,
                                degrees=self.goal.tolist())
            high = bool(np.any(abs(self.current) > self.cfg["maximum_current_ma"]))
            self.overload_since = (self.overload_since or now) if high else None
            if (
                self.overload_since
                and now - self.overload_since > self.cfg["maximum_current_duration_sec"]
            ):
                raise RuntimeError("persistent gripper overcurrent")
            if self.sync_read_lost_at is not None:
                self.sync_read_lost_at = None
                if not self.enabled and self.command is None and not self.fault:
                    self.reason = "waiting_for_explicit_enable"
                self.get_logger().info("EE telemetry recovered; fresh position, current and hardware status confirmed")
        except CorruptSyncRead as exc:
            if self.sync_read_lost_at is None:
                self.sync_read_lost_at = time.monotonic()
            self.measured_valid = False
            self.done = False
            self.stable_since = None
            self.contact_since = [None] * 3
            self.slip_since = [None] * 3
            self.reason = "waiting for fresh EE position/current after corrupt sync read"
            if not (self.enabled or self.transport_may_be_enabled or self.command is not None
                    or self.hold_feedback_pending):
                # Arm activation creates the socket. Before any enable request
                # there is no EE command to cancel and the driver can wait.
                self.reason = "waiting_for_ee_feedback_before_enable"
            elif time.monotonic() - self.sync_read_lost_at >= self.cfg["feedback_fault_timeout_sec"]:
                self.hold_feedback_pending = True
                self.handle_fault(RuntimeError(f"EE feedback did not recover: {exc}"))
                self.requires_reenable = True
        except (OSError, ValueError, RuntimeError) as exc:
            self.handle_fault(exc)
        self.pub.publish(
            String(
                data=json.dumps(
                    dict(
                        stamp=self.get_clock().now().nanoseconds / 1e9,
                        boot=self.owner,
                        enabled=self.enabled,
                        token=self.token,
                        done=self.done,
                        fault=self.fault,
                        stall_recovery_available=self.stall_direction is not None,
                        requires_reenable=self.requires_reenable,
                        recovering_telemetry=(self.sync_read_lost_at is not None or self.hold_feedback_pending)
                        and self.fault is None,
                        hold_feedback_pending=self.hold_feedback_pending,
                        measurement_valid=self.measured_valid,
                        measurement_stamp=self.measurement_stamp,
                        degrees=self.position.tolist() if self.measured_valid else None,
                        current_ma=(
                            self.current.tolist() if self.measured_valid else None
                        ),
                        contact=self.contact.tolist(),
                        roll_limits_deg=self.limits[0].tolist(),
                        commanded_deg=self.goal.tolist(),
                        finger_contact_deg=self.contact_position[1:],
                        finger_hold_target_deg=self.hold_target[1:],
                        finger_retighten_steps=self.retighten_steps[1:],
                        reason=self.reason,
                    )
                )
            )
        )

    def back_off_stall(self, now, dt):
        if now - self.started > 8.0:
            raise RuntimeError("EE stall backoff did not unload in 8s")
        if not self.enabled:
            self.transport_may_be_enabled = True
            hold = request(self.cfg["socket"], "enable", owner=self.owner,
                           current_cap_ma=self.cfg["maximum_current_ma"],
                           speed_deg_s=self.cfg["stall_backoff_speed_deg_s"])
            self.goal = np.asarray(hold["degrees"], float)
            if not self.valid_goal(self.goal):
                raise RuntimeError("EE position outside limits during backoff")
            stationary = self.stall_direction == 0
            self.stall_backoff_target[stationary] = self.goal[stationary]
            self.enabled = True
        target = self.stall_backoff_target
        arrived = np.all(abs(self.position - target) <= self.cfg["arrival_deg"])
        unloaded = np.all(abs(self.current) <= self.cfg["stall_release_current_ma"])
        self.stable_since = (self.stable_since or now) if arrived and unloaded else None
        self.reason = "backing off EE stall"
        self.goal += np.clip(target - self.goal,
                             -self.cfg["stall_backoff_speed_deg_s"] * dt,
                             self.cfg["stall_backoff_speed_deg_s"] * dt)
        request(self.cfg["socket"], "move", owner=self.owner, degrees=self.goal.tolist())
        if (self.stable_since is not None
                and now - self.stable_since >= self.cfg["stall_release_confirm_sec"]):
            self.stop("EE stall unloaded and held")
            # A failed hold overwrites fault and must remain latched.
            if self.fault in ("gripper stalled", "gripper roll stalled"):
                self.fault = None
                self.done = True
                self.get_logger().info("EE stall unloaded; measured position held")

    def handle_fault(self, exc):
        self.sync_read_lost_at = None
        self.measured_valid = False
        self.reason = str(exc)
        if self.reason not in ("gripper stalled", "gripper roll stalled"):
            self.stall_direction = None
        if self.enabled or self.command is not None or self.hold_feedback_pending:
            self.fault = str(exc)
            self.stop(self.fault)
            self.hold_feedback_pending = False


def main(args=None):
    rclpy.init(args=args)
    node = Gripper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop("shutdown")
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
