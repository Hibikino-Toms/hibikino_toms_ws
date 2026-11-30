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
from .transport import LIMITS, request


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
        for key in (
            "rate_hz",
            "command_timeout_sec",
            "move_timeout_sec",
            "arrival_deg",
            "stable_sec",
            "grasp_stable_sec",
            "speed_deg_s",
            "acceleration_deg_s2",
            "contact_current_ma",
            "maximum_current_ma",
            "maximum_current_duration_sec",
            "contact_confirm_sec",
            "stall_sec",
        ):
            if not math.isfinite(float(self.cfg[key])) or self.cfg[key] <= 0:
                raise ValueError("invalid " + key)
        if not self.cfg["contact_current_ma"] < self.cfg["maximum_current_ma"] <= 500:
            raise ValueError("invalid current thresholds")
        if self.cfg["speed_deg_s"] > 20:
            raise ValueError("EE velocity exceeds commissioning bound")
        self.limits = np.asarray(
            [self.cfg[k + "_limits_deg"] for k in ("roll", "right", "left")], float
        )
        hardware_limits = np.asarray(list(LIMITS.values()), float)
        self.initial = np.asarray(self.cfg["initial_deg"], float)
        if (self.limits.shape != (3, 2) or not np.isfinite(self.limits).all()
                or np.any(self.limits[:, 0] >= self.limits[:, 1])
                or np.any(self.limits[:, 0] < hardware_limits[:, 0])
                or np.any(self.limits[:, 1] > hardware_limits[:, 1])
                or not self.valid_goal(self.initial)):
            raise ValueError("invalid EE limits or initial_deg")
        if self.get_parameter("backend").value not in ("sim", "shared"):
            raise ValueError("backend must be sim or shared")
        self.sim = self.get_parameter("backend").value == "sim"
        self.measured_valid = self.sim
        self.measurement_stamp = None
        self.owner = uuid.uuid4().hex
        self.boot_time = self.get_clock().now().nanoseconds / 1e9
        self.enabled = False
        self.fault = None
        self.command = None
        self.token = None
        self.done = False
        self.position = self.initial.copy()
        self.velocity = np.zeros(3)
        self.goal = self.position.copy()
        self.contact = np.zeros(3, bool)
        self.grasp_stalled = False
        self.contact_since = [None] * 3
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

    def stop(self, reason):
        if not self.sim:
            try:
                request(self.cfg["socket"], "stop", owner=self.owner)
            except (OSError, ValueError, RuntimeError) as exc:
                self.fault = "stop communication failed: " + str(exc)
        self.enabled = False
        self.done = False
        self.velocity[:] = 0
        self.command = None
        self.reason = reason

    def valid_goal(self, goal):
        return (goal.shape == (3,) and np.isfinite(goal).all()
                and np.all(goal >= self.limits[:, 0]) and np.all(goal <= self.limits[:, 1]))

    def receive(self, msg):
        try:
            d = json.loads(msg.data)
            stamp = float(d["stamp"])
            if (
                not self.boot_time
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
            if d["token"] != self.token:
                self.token = d["token"]
                self.done = False
                self.stable_since = None
                self.started = time.monotonic()
                self.contact[:] = False
                self.contact_since = [None] * 3
                self.grasp_stalled = False
                self.progress_time = self.started
                self.progress_position = self.position.copy()
            self.command = (d, time.monotonic())
        except (ValueError, KeyError, TypeError) as exc:
            self.fault = str(exc)
            self.stop(self.fault)

    def tick(self):
        now = time.monotonic()
        dt = min(0.1, now - self.last)
        self.last = now
        try:
            if not self.sim:
                sample = request(self.cfg["socket"], "sample")
                if sample["fault"]:
                    raise RuntimeError(sample["fault"])
                axes = sample["axes"]
                self.position = np.array([v["degree"] for v in axes])
                self.current = np.array([v["current_ma"] for v in axes])
                if self.enabled and np.max(
                    abs(self.position - self.goal)
                ) > self.cfg.get("maximum_following_error_deg", 10.0):
                    raise RuntimeError("gripper following error")
                self.measured_valid = True
                self.measurement_stamp = self.get_clock().now().nanoseconds / 1e9
            if (
                self.command
                and now - self.command[1] > self.cfg["command_timeout_sec"]
            ):
                if self.command[0]["op"] == "home":
                    raise RuntimeError("EE homing command lease expired")
                self.stop("command_expired")
            if self.command:
                d = self.command[0]
                if d["op"] == "enable" and not self.enabled:
                    if not self.measured_valid:
                        raise RuntimeError("fresh EE position required before enabling")
                    self.goal = self.position.copy()
                    if not self.sim:
                        hold = request(
                            self.cfg["socket"],
                            "enable",
                            owner=self.owner,
                            current_cap_ma=self.cfg["maximum_current_ma"],
                            speed_deg_s=self.cfg["speed_deg_s"],
                        )
                        self.goal = np.asarray(hold["degrees"], float)
                    self.enabled = True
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
                    target = self.initial.copy() if d["op"] == "home" else np.array(d["degrees"])
                    if d["op"] == "grasp":
                        for i in (1, 2):
                            touching = (
                                abs(self.current[i]) >= self.cfg["contact_current_ma"]
                            )
                            self.contact_since[i] = (
                                (self.contact_since[i] or now) if touching else None
                            )
                            if (
                                self.contact_since[i]
                                and now - self.contact_since[i]
                                >= self.cfg["contact_confirm_sec"]
                            ):
                                self.contact[i] = True
                            if self.contact[i]:
                                self.goal[i] = self.position[i]
                                self.velocity[i] = 0.0
                                target[i] = self.position[i]
                    desired = np.clip(
                        (target - self.goal) / max(dt, 0.001),
                        -self.cfg["speed_deg_s"],
                        self.cfg["speed_deg_s"],
                    )
                    self.velocity += np.clip(
                        desired - self.velocity,
                        -self.cfg["acceleration_deg_s2"] * dt,
                        self.cfg["acceleration_deg_s2"] * dt,
                    )
                    step = self.velocity * dt
                    self.goal += np.sign(target - self.goal) * np.minimum(
                        abs(step), abs(target - self.goal)
                    )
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
                            abs(target[i] - self.position[i]) <= self.cfg["arrival_deg"]
                            for i in (1, 2)
                        )
                        arrived = bool(
                            (self.contact[1] and self.contact[2])
                            or fingers_at_target
                            or self.grasp_stalled
                        )
                    self.stable_since = (self.stable_since or now) if arrived else None
                    stable_duration = (
                        self.cfg["grasp_stable_sec"]
                        if d["op"] == "grasp" else self.cfg["stable_sec"]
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
                        if np.any(
                            moving
                            & (abs(self.position - self.progress_position) < 0.2)
                            & ~self.contact
                        ):
                            if d["op"] == "grasp":
                                # A stalled close with no measured load is a
                                # bounded retry outcome, not a successful grip.
                                # Current caps and persistent-overcurrent
                                # protection below remain active.
                                self.grasp_stalled = True
                                self.done = True
                                self.reason = "grasp_no_contact_stalled"
                            else:
                                raise RuntimeError("gripper stalled")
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
        except (OSError, ValueError, RuntimeError) as exc:
            self.measured_valid = False
            self.reason = str(exc)
            if self.enabled or self.command is not None:
                self.fault = str(exc)
                try:
                    self.stop(self.fault)
                except (OSError, ValueError, RuntimeError):
                    pass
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
                        measurement_valid=self.measured_valid,
                        measurement_stamp=self.measurement_stamp,
                        degrees=self.position.tolist() if self.measured_valid else None,
                        current_ma=(
                            self.current.tolist() if self.measured_valid else None
                        ),
                        contact=self.contact.tolist(),
                        reason=self.reason,
                    )
                )
            )
        )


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
