"""Patrol arm owner with a leased, measured joint/Z endpoint for near harvesting."""

import json
import time
import numpy as np
import rclpy
from std_msgs.msg import String
from .arm_controller_patrol_tracker import PatrolTracker
from .modules.joint_startup import JointStartup

GRAB_Y_DRIFT_TOLERANCE_M = 0.010


class GrabTracker(PatrolTracker):
    def __init__(self):
        super().__init__()
        self.declare_parameter("grab_segment_timeout_sec", 120.0)
        self.grab_command = None
        self.grab_token = None
        self.grab_done = False
        self.grab_error = None
        self.grab_y = None
        self.grab_y_motion_active = False
        self.grab_pub = self.create_publisher(String, "/grab/motion_state", 1)
        self.create_subscription(
            String, "/grab/motion", self.receive_grab, 1, callback_group=self.goal_group
        )

    def receive_grab(self, msg):
        try:
            d = json.loads(msg.data)
            active = self.request[0] if self.request else {}
            if (
                self.mode != "GRAB"
                or active.get("mode") != "GRAB"
                or any(
                    d.get(k) != active.get(k)
                    for k in ("session", "cycle", "request", "tracker_boot")
                )
                or not -0.05
                <= self.get_clock().now().nanoseconds / 1e9 - d["stamp"]
                <= 0.4
            ):
                return
            q = np.asarray(d["joints"], float)
            z = float(d["z_m"])
            if q.shape != (3,) or not np.isfinite(q).all() or not np.isfinite(z):
                return
            if np.any(q < self.solver.limits[:, 0]) or np.any(
                q > self.solver.limits[:, 1]
            ):
                raise ValueError("near-harvest joint target outside limits")
            if (
                not self.z_control.cfg["min_position_m"]
                <= z
                <= self.z_control.cfg["max_position_m"]
            ):
                raise ValueError("near-harvest Z target outside limits")
            if "y_m" in d:
                y = float(d["y_m"])
                if d.get("purpose") not in ("retreat", "restore", "release") or not np.isfinite(y) or not (
                    0.0 <= y <= self.stage_cfg["goal_max_m"]
                ):
                    raise ValueError("invalid near-harvest Y target")
                d["y_m"] = y
            if not isinstance(d["token"], str):
                return
            self.grab_command = (d, time.monotonic())
        except (ValueError, KeyError, TypeError) as exc:
            self.grab_error = str(exc)

    def _control_tick(self):
        if (
            not hasattr(self, "grab_command")
            or not self.request
            or self.request[0]["mode"] != "GRAB"
        ):
            return super()._control_tick()
        now = time.monotonic()
        try:
            if self.activation_failed or not self.tracking_ready:
                raise RuntimeError("near-harvest arm is unavailable")
            if now - self.request[1] > self.mc["command_lease_sec"]:
                raise RuntimeError("near-harvest mission lease expired")
            if self.applied != (
                self.request[0]["session"],
                self.request[0]["cycle"],
                self.request[0]["request"],
            ):
                self._enter(self.request[0])
                self.grab_token = None
                self.grab_error = None
                self.grab_y = self.stage_position()
                self.grab_y_motion_active = False
            self.y_control.poll(now)
            self.z_control.state = self.z_control.backend.tick(now)
            q = np.asarray(self.backend.read_joints())
            y, z = self.stage_position(), self.current_z()
            if y is None or not self.y_control.ready:
                raise RuntimeError("Y stage is unreferenced or disabled during near harvest")
            if not self.z_control.state["homed"] or self.z_control.state.get(
                "fault"
            ) not in (None, "NONE", ""):
                raise RuntimeError("Z reference/fault during near harvest")
            self._measure_stop(q, y, z, now)
            command = self.grab_command
            active = self.request[0]
            if (self.hard_stop_requested or self.grab_error or command is None
                    or now - command[1] > 0.4
                    or any(command[0].get(k) != active.get(k)
                           for k in ("session", "cycle", "request", "tracker_boot"))):
                self.y_control.hold("grab_wait_fresh_goal")
                if self.grab_y_motion_active:
                    self.grab_error = self.grab_error or "Y retreat interrupted; fresh handover required"
                elif abs(y - self.grab_y) > GRAB_Y_DRIFT_TOLERANCE_M:
                    self.grab_error = self.grab_error or "Y moved outside the near-harvest retreat"
                # A mode handover sends YSTOP. Let the firmware finish its
                # stopping phase; a transient non-IDLE phase is not evidence
                # that the stage drifted from the captured handover position.
                self._hold_planar(q, "grab_wait_fresh_goal")
                if self.z_control.state["busy"]:
                    self.z_control.backend.stop()
                self.grab_done = False
            else:
                d = command[0]
                target_y = d.get("y_m", self.grab_y)
                y_tolerance = max(self.stage_cfg["tolerance_pulses"],
                                  self.stage_cfg["brake_pulses"]) * self.stage_cfg["m_per_pulse"]
                segment_timeout = self.get_parameter("grab_segment_timeout_sec").value
                if d["token"] != self.grab_token:
                    target = np.asarray(d["joints"])
                    # The configured release yaw is a single endpoint move;
                    # allow its larger angular delta while retaining the
                    # joint limits, following-error check, and segment timeout.
                    long_segment = d.get("purpose") in ("retreat", "restore", "release")
                    if ((not long_segment and max(abs(target - q)) > 0.35)
                            or (not long_segment and abs(d["z_m"] - z) > 0.03)):
                        raise ValueError("near-harvest segment exceeds 20deg/30mm")
                    self.grab_token = d["token"]
                    self.grab_done = False
                    self.hold_sent = False
                    self.motion = JointStartup(
                        [target.tolist()],
                        self.solver.limits,
                        self.get_parameter("max_joint_velocity_rad_s").value,
                        self.get_parameter("max_joint_acceleration_rad_s2").value,
                        0.5,
                        segment_timeout,
                        self.mc["joint_arrival_rad"],
                    )
                    self.z_move_id = None
                    self.move_started = now
                if (
                    max(abs(np.asarray(self.last_command) - q))
                    > self.get_parameter("max_following_error_rad").value
                ):
                    raise RuntimeError("following error during near harvest")
                if "y_m" not in d and abs(y - self.grab_y) > GRAB_Y_DRIFT_TOLERANCE_M:
                    raise RuntimeError("Y moved outside the near-harvest retreat")
                y_moving = self.y_control.state["direction"] != 0 or self.y_control.state["phase"] != 0
                if "y_m" in d and (abs(target_y - y) > y_tolerance or y_moving):
                    self.grab_done = False
                    self._hold_arm_only(q, "grab_y_retreat")
                    self.grab_y_motion_active = True
                    self.y_control.command(target_y, now)
                elif abs(d["z_m"] - z) > 0.002 or self.z_control.state["busy"]:
                    self._hold_planar(q, "grab_z_alignment")
                    if self.z_move_id is None:
                        self.z_move_id = self.z_control.backend.move(
                            d["z_m"], self.z_control.cfg["speed_m_s"]
                        )
                else:
                    if "y_m" in d:
                        self.y_control.hold("grab_y_retreat_complete")
                        self.grab_y = y
                        self.grab_y_motion_active = False
                    cmd, done = self.motion.step(q, now)
                    self.send_command(cmd)
                    self.last_command = list(cmd)
                    self.grab_done = bool(done and self.stopped)
                if not self.grab_done and now - self.move_started > segment_timeout:
                    raise RuntimeError("near-harvest segment timeout")
            self.diag.update(
                measured_joints=q.tolist(),
                reason="near_harvest",
                actual_pose=self.solver.forward_kinematics(q).tolist(),
            )
            self.publish_actual(self.solver.forward_kinematics(q))
        except ValueError as exc:
            self.grab_error = str(exc)
            self.y_control.hold("grab_plan_rejected")
            measured = self.backend.read_joints()
            self._hold_planar(measured, "grab_plan_rejected")
            self.z_control.backend.stop()
        except Exception as exc:
            self._fault(str(exc))
        self.grab_pub.publish(
            String(
                data=json.dumps(
                    dict(
                        stamp=self.get_clock().now().nanoseconds / 1e9,
                        token=self.grab_token,
                        done=self.grab_done,
                        error=self.grab_error,
                        session=self.owner,
                        cycle=self.request[0]["cycle"],
                        request=self.request[0]["request"],
                    )
                )
            )
        )

    def _hold_arm_only(self, measured, reason):
        """Hold arm joints without cancelling an active Y-stage move."""
        if not self.hold_sent:
            self.send_command(measured)
            self.last_command = list(measured)
            self.hold_sent = True
        self.last_velocity = [0.0, 0.0, 0.0]
        self.diag["reason"] = reason


def main(args=None):
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init(args=args)
    node = GrabTracker()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
