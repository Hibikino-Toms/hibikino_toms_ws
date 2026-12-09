"""Patrol arm owner with a leased, measured joint/Z endpoint for near harvesting."""

import json
import time
import numpy as np
import rclpy
from std_msgs.msg import String
from y_axis_controller_pkg.startup_reset import YDriveProbe
from .arm_controller_patrol_tracker import PatrolTracker
from .modules.can_mixed_backend import DynamixelFeedbackLost
from .modules.joint_path import JointPath, JointPathMotion
from .modules.moveit_motion import MoveItWaypointMotion, MoveItCurveMotion, moveit_tracking_step
from .modules.stage_tracking import YStopFence

GRAB_Y_DRIFT_TOLERANCE_M = 0.010
CONTINUOUS_PURPOSES = ("view", "entry_xy", "entry_retrace")
PARALLEL_ENDPOINTS = ("entry_staging", "grasp_retry", "retreat", "retreat_q1", "restore", "release")


class _JointLimitRecoveryTick(Exception):
    """End this timer cycle after issuing the bounded inward joint command."""


class GrabTracker(PatrolTracker):
    waypoint_motion = MoveItWaypointMotion
    tracking_step = staticmethod(moveit_tracking_step)
    parallel_return_axes = True

    def camera_tf_height(self):
        # Use the signed mount offset in the effective tracking config.
        return None

    def __init__(self):
        # Load the compiled planner before opening any motor port.
        from toms_moveit_totg import Trajectory  # noqa: F401
        super().__init__()
        self.get_logger().info("MoveIt 2 TOTG enabled for transit and truss tracking")
        self.declare_parameter("grab_segment_timeout_sec", 120.0)
        self.grab_command = None
        self.grab_token = None
        self.grab_done = False
        self.grab_phase = "IDLE"
        self.grab_error = None
        self.grab_y = None
        self.grab_y_motion_active = False
        self.grab_y_stop_fence = None
        self.grab_path_progress = None
        self.grab_path_fraction = None
        self.grab_measured_progress = None
        self.entry_z_y_stop_fence = None
        self.entry_z_y_stop_confirmed = False
        self.dxl_interruption = None
        self.dxl_missing_since = None
        self.y_interruption = None
        self.y_recovery_ready = False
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
                if d.get("purpose") not in (*PARALLEL_ENDPOINTS, "view") or not np.isfinite(y) or not (
                    0.0 <= y <= self.stage_cfg["goal_max_m"]
                ):
                    raise ValueError("invalid near-harvest Y target")
                d["y_m"] = y
                if d.get("purpose") == "view":
                    start_y = float(d["view_y_start_m"])
                    if ("joint_path" not in d or not 0.0 <= start_y <= self.stage_cfg["goal_max_m"]
                            or d.get("view_y_order") not in ("parallel", "before", "after")
                            or d.get("pause", False)):
                        raise ValueError("invalid Y-assisted view path")
                    d["view_y_start_m"] = start_y
            if not isinstance(d["token"], str):
                return
            if "retrace_legs" in d:
                legs = d["retrace_legs"]
                if (d.get("purpose") != "entry_retrace"
                        or any(name in d for name in ("y_m", "joint_path", "reverse_prefix"))
                        or d.get("pause", False)
                        or not isinstance(legs, list) or not 2 <= len(legs) <= 16
                        or any(not isinstance(leg, list) or len(leg) != 2
                               or not isinstance(leg[0], list) or not 2 <= len(leg[0]) <= 128
                               or not isinstance(leg[1], list) or len(leg[1]) != 2
                               for leg in legs)
                        or not np.array_equal(legs[-1][0][0], q)):
                    raise ValueError("invalid combined near-harvest retrace")
            elif "joint_path" in d:
                path = d["joint_path"]
                reverse = d.get("reverse_prefix")
                if (d.get("purpose") not in CONTINUOUS_PURPOSES
                        or ("y_m" in d and d.get("purpose") != "view")
                        or not isinstance(path, list) or not 2 <= len(path) <= 128
                        or reverse is not None and (
                            d["purpose"] != "entry_retrace" or not isinstance(reverse, list)
                            or len(reverse) != 2)
                        or not np.array_equal(path[0 if reverse is not None else -1], q)
                        or type(d.get("pause", False)) is not bool):
                    raise ValueError("invalid continuous near-harvest path")
            elif d.get("pause", False):
                raise ValueError("cannot pause an individual near-harvest endpoint")
            self.grab_command = (d, time.monotonic())
        except (ValueError, KeyError, TypeError) as exc:
            self.grab_error = str(exc)

    def _control_tick(self):
        if getattr(self, "y_interruption", None) is not None:
            self._recover_y_stage(time.monotonic())
            return
        if getattr(self, "dxl_interruption", None) is not None:
            self._recover_dxl_hold(time.monotonic())
            return
        if (
            not hasattr(self, "grab_command")
            or not self.request
            or self.request[0]["mode"] != "GRAB"
        ):
            return super()._control_tick()
        now = time.monotonic()
        z = None
        try:
            if self.activation_failed or not self.tracking_ready:
                raise RuntimeError("near-harvest arm is unavailable")
            if self.hold_expired_mission(self.request, now):
                return
            if self.applied != (
                self.request[0]["session"],
                self.request[0]["cycle"],
                self.request[0]["request"],
            ):
                self._enter(self.request[0])
                self.grab_token = None
                self.grab_path_progress = None
                self.grab_path_fraction = None
                self.grab_measured_progress = None
                self.grab_error = None
                self.grab_y = self.stage_position()
                self.grab_y_motion_active = False
                self.grab_y_stop_fence = None
            self.y_control.poll(now)
            self.z_control.state = self.z_control.backend.tick(now)
            q = np.asarray(self.backend.read_joints())
            checked_motion_active = not self.grab_done and (
                isinstance(self.motion, JointPathMotion)
                or self.motion is not None and self.grab_command is not None
                and self.grab_command[0].get("purpose") == "entry_staging"
            )
            if self._joint_limit_recovery_tick(q):
                if checked_motion_active:
                    self.grab_error = "approved motion interrupted by joint limit recovery"
                if self.grab_y_motion_active or self.z_control.state["busy"]:
                    self.y_control.hold("grab_joint_limit_recovery")
                    if self.z_control.state["busy"]:
                        self.z_control.backend.stop()
                    self.grab_error = "combined motion interrupted by joint limit recovery"
                self.grab_done = False
                self.grab_phase = "JOINT_LIMIT_RECOVERY"
                raise _JointLimitRecoveryTick()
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
                    or (command[0]["token"] == self.grab_token and self.motion is None)
                    or any(command[0].get(k) != active.get(k)
                           for k in ("session", "cycle", "request", "tracker_boot"))):
                self.y_control.hold("grab_wait_fresh_goal")
                if isinstance(self.motion, (JointPathMotion, MoveItWaypointMotion)):
                    if not self.grab_done:
                        self.grab_error = self.grab_error or "continuous path interrupted; fresh handover required"
                    self.motion = None
                if self.grab_y_motion_active:
                    self.grab_error = self.grab_error or "near-harvest Y motion interrupted; fresh handover required"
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
                                  self.stage_cfg["brake_pulses"])
                view_order = d.get("view_y_order") if d.get("purpose") == "view" and "y_m" in d else None
                if view_order is not None:
                    lower, upper = sorted((d["view_y_start_m"], target_y))
                    if not lower - 0.003 <= y <= upper + 0.003:
                        raise ValueError("Y left the certified view range")
                segment_timeout = self.get_parameter("grab_segment_timeout_sec").value
                if d["token"] != self.grab_token:
                    target = np.asarray(d["joints"])
                    # Planned entry includes a Z alignment that can span more
                    # than 30 mm. The absolute axis limits, bounded speeds,
                    # following-error check and deadline still apply.
                    planned_segment = d.get("purpose") in (
                        "entry", "entry_z", "entry_xy", "entry_retrace", "view",
                        *PARALLEL_ENDPOINTS,
                    )
                    if not planned_segment and (max(abs(target - q)) > 0.35 or abs(d["z_m"] - z) > 0.03):
                        raise ValueError("near-harvest segment exceeds 20deg/30mm")
                    if view_order is not None and abs(y - d["view_y_start_m"]) > 0.002:
                        raise ValueError("view Y start differs from measured stage")
                    self.grab_token = d["token"]
                    self.grab_done = False
                    self.grab_path_progress = None
                    self.grab_path_fraction = None
                    self.grab_measured_progress = None
                    self.hold_sent = False
                    self.entry_z_y_stop_fence = None
                    self.entry_z_y_stop_confirmed = False
                    self.view_first_axis_complete = False
                    self.grab_phase = (
                        "Z_MOVING" if d.get("purpose") == "entry_z"
                        else "VIEW_Y_MOVING" if view_order is not None
                        else "XYZ_MOVING" if d.get("purpose") in PARALLEL_ENDPOINTS
                        else "XY_MOVING"
                    )
                    velocity = self.get_parameter("max_joint_velocity_rad_s").value
                    acceleration = self.get_parameter("max_joint_acceleration_rad_s2").value
                    if "joint_path" in d or "retrace_legs" in d:
                        if "retrace_legs" in d:
                            path = JointPath.join_retraces(d["retrace_legs"], self.solver.limits, smooth=True)
                        else:
                            start, *waypoints = d["joint_path"]
                            path = JointPath(start, waypoints, self.solver.limits, smooth=True)
                            if d.get("reverse_prefix") is not None:
                                path = path.reverse_prefix(*d["reverse_prefix"])
                        if np.max(np.abs(path.controls[0, 0] - q)) > 0.02:
                            raise ValueError("continuous path start differs from measured joints")
                        is_view = d.get("purpose") == "view"
                        args = (path, velocity, acceleration, segment_timeout, self.mc["joint_arrival_rad"])
                        self.motion = MoveItCurveMotion(*args, split_for_speed=d.get("purpose") != "entry_xy")
                        if d.get("purpose") == "entry_xy":
                            self.get_logger().info(
                                "MoveIt entry trajectory planned: %.2fs across %d joint segments"
                                % (self.motion.ends[-1], len(path.intervals))
                            )
                        if is_view:
                            self.get_logger().info(
                                "View trajectory planned: %.2fs across %d joint segments; Y=%s"
                                % (self.motion.ends[-1], len(path.intervals), view_order or "held")
                            )
                        elif "retrace_legs" in d:
                            self.get_logger().info(
                                "Entry retrace planned: %.2fs across %d saved curves"
                                % (self.motion.ends[-1], len(d["retrace_legs"]))
                            )
                    else:
                        self.motion = self.waypoint_motion(
                            [target.tolist()], self.solver.limits, velocity, acceleration,
                            0.5, segment_timeout, self.mc["joint_arrival_rad"],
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
                z_unsettled = self.z_control.state["busy"] or abs(z - d["z_m"]) > 0.002
                entry_z_waiting_for_y = False
                if d.get("purpose") == "entry_z" and not self.entry_z_y_stop_confirmed:
                    if self.entry_z_y_stop_fence is None:
                        had_active_goal = self.y_control.goal_active
                        if y_moving or had_active_goal:
                            before_stop = self.y_control.state
                            self.y_control.hold("grab_entry_z_wait_for_y_stop")
                            if not had_active_goal:
                                self.y_control.backend.send("YSTOP")
                            self.entry_z_y_stop_fence = YStopFence(
                                before_stop, now, self.y_control.cfg["settle_sec"]
                            )
                            entry_z_waiting_for_y = True
                        else:
                            self.entry_z_y_stop_confirmed = True
                    elif self.entry_z_y_stop_fence.ready(self.y_control.state, now):
                        self.entry_z_y_stop_fence = None
                        self.entry_z_y_stop_confirmed = True
                    else:
                        entry_z_waiting_for_y = True

                if entry_z_waiting_for_y:
                    self.grab_done = False
                    self.grab_phase = "WAITING_Y_STOP"
                    self._hold_planar(q, "entry_z_waiting_for_y_stop")
                elif (d.get("purpose") == "entry_xy" or isinstance(self.motion, JointPathMotion)
                        ) and (z_unsettled or (y_moving and view_order is None)):
                    raise ValueError("continuous path requires stopped Z and approved Y motion")
                elif d.get("purpose") == "entry_z":
                    self._hold_planar(q, "entry_z_waiting_for_measured_stop")
                    if self.z_move_id is None and not self.z_control.state["busy"] and z_unsettled:
                        self.z_move_id = self.z_control.backend.move(
                            d["z_m"], self.z_control.cfg["speed_m_s"]
                        )
                    z_command_confirmed = (
                        self.z_move_id is None
                        or self.z_control.state["command_id"] == self.z_move_id
                    )
                    self.grab_done = bool(not z_unsettled and z_command_confirmed and self.stopped)
                    self.grab_phase = "Z_STOPPED" if self.grab_done else "Z_MOVING"
                else:
                    parallel = d.get("purpose") in PARALLEL_ENDPOINTS or view_order in ("parallel", "after")
                    waiting_for_arm = view_order == "after" and not self.view_first_axis_complete
                    y_already_stopped = view_order == "before" and self.view_first_axis_complete
                    if waiting_for_arm or y_already_stopped:
                        held_y = d["view_y_start_m"] if waiting_for_arm else target_y
                        if y_moving or abs(y - held_y) > 0.003:
                            raise ValueError("Y moved during the arm-only leg of the view")
                        y_pending = waiting_for_arm
                    else:
                        y_pending = "y_m" in d and self._grab_y_pending(target_y, y, y_tolerance, now)
                        if view_order == "before" and not y_pending:
                            self.view_first_axis_complete = True
                            self.grab_phase = "XY_MOVING"
                            self.get_logger().info("View Y stopped at target; start arm trajectory")
                    self.grab_y_motion_active = y_pending and not waiting_for_arm
                    if z_unsettled and self.z_move_id is None and not self.z_control.state["busy"]:
                        self.z_move_id = self.z_control.backend.move(
                            d["z_m"], self.z_control.cfg["speed_m_s"]
                        )
                    z_confirmed = (
                        not z_unsettled and
                        (self.z_move_id is None or self.z_control.state["command_id"] == self.z_move_id)
                    )
                    if not parallel and y_pending:
                        # The Y endpoint owns its command and stop fence here.
                        self._hold_arm_joints(q, "grab_wait_y_endpoint")
                        self.grab_done = False
                        cmd, done = None, False
                    elif not parallel and not z_confirmed:
                        self._hold_planar(q, "grab_z_alignment")
                        self.grab_done = False
                        cmd, done = None, False
                    elif isinstance(self.motion, JointPathMotion):
                        cmd, arrived = self.motion.step(q, now, d.get("pause", False))
                        self.grab_path_progress = self.motion.index
                        self.grab_path_fraction = self.motion.fraction
                        measured_index = self.grab_measured_progress or 0
                        while measured_index < self.grab_path_progress:
                            start, _, _, end = self.motion.path.controls[measured_index]
                            delta = end - start
                            length = np.linalg.norm(delta)
                            if length > 1e-9 and (q - end) @ delta < -0.001 * length:
                                break
                            measured_index += 1
                        self.grab_measured_progress = measured_index
                        done = (arrived and now - self.motion.stopped_at
                                >= self.mc["stop_window_sec"] * 0.9)
                    else:
                        cmd, done = self.motion.step(q, now)
                    if cmd is not None:
                        self.send_command(cmd)
                        self.last_command = list(cmd)
                        self.hold_sent = False
                    if waiting_for_arm and done and self.stopped:
                        self.view_first_axis_complete = True
                    self.grab_done = bool(done and z_confirmed and not y_pending and self.stopped)
                    if self.grab_done:
                        self.grab_phase = (
                            "XY_PAUSED" if isinstance(self.motion, JointPathMotion) and self.motion.pausing
                            else "XY_DONE"
                        )
                    elif isinstance(self.motion, JointPathMotion) and self.motion.pausing:
                        self.grab_phase = "XY_BRAKING"
                if not self.grab_done and now - self.move_started > segment_timeout:
                    raise ValueError("near-harvest segment timeout")
            self.diag.update(
                measured_joints=q.tolist(),
                reason="near_harvest",
                actual_pose=self.solver.forward_kinematics(q).tolist(),
            )
            self.publish_actual(self.solver.forward_kinematics(q))
        except DynamixelFeedbackLost as exc:
            self.grab_done = False
            self.grab_error = str(exc)
            self._fault(exc)
        except _JointLimitRecoveryTick:
            pass
        except ValueError as exc:
            self.grab_error = str(exc)
            self.grab_done = False
            self.y_control.hold("grab_plan_rejected")
            measured = self.backend.read_joints()
            self._hold_planar(measured, "grab_plan_rejected")
            self.z_control.backend.stop()
        except Exception as exc:
            self.grab_done = False
            self.grab_error = str(exc)
            self._fault(str(exc))
        self.grab_pub.publish(
            String(
                data=json.dumps(
                    dict(
                        stamp=self.get_clock().now().nanoseconds / 1e9,
                        token=self.grab_token,
                        done=self.grab_done,
                        z_m=z if self.grab_done else None,
                        phase=self.grab_phase,
                        waypoint_index=self.grab_path_progress,
                        waypoint_fraction=self.grab_path_fraction,
                        measured_waypoint_index=self.grab_measured_progress,
                        error=self.grab_error,
                        session=self.owner,
                        cycle=self.request[0]["cycle"],
                        request=self.request[0]["request"],
                    )
                )
            )
        )

    def _interrupt_for_dxl_loss(self, reason):
        self.arrived = self.stopped = False
        self.motion = self.grab_command = None
        self.hold_sent = False
        self.samples.clear()
        self.motion_issue = "dxl_feedback_interrupted"
        self.grab_phase = "FEEDBACK_INTERRUPTED"
        try:
            self.y_control.hold(self.motion_issue)
            self.y_control.backend.send("YSTOP")
            self.z_control.backend.stop()
        except Exception as exc:
            self._fault("Could not stop linear axes after Q3 feedback loss: " + str(exc))
            return
        self.dxl_interruption = (self.applied, time.monotonic())
        self.dxl_missing_since = self.dxl_interruption[1]
        self.diag.update(reason=self.motion_issue, detail=reason)
        self.get_logger().warning("Motion cancelled after Q3 feedback loss: " + reason)

    def _fault(self, reason):
        if (isinstance(reason, DynamixelFeedbackLost) and self.tracking_ready
                and self.applied is not None and not self.hard_stop_requested
                and not self.return_y_home and not self.return_z_home
                and self.mission_cfg.get("recovery", {}).get("enabled", True)):
            self._interrupt_for_dxl_loss(str(reason))
            return
        y = getattr(self.y_control, "state", None) or {}
        if (getattr(self, "y_interruption", None) is None and self.tracking_ready
                and self.applied is not None and not self.hard_stop_requested
                and self.mission_cfg.get("recovery", {}).get("enabled", True)
                and y.get("fault") == "NO_SPEED_PULSES"
                and str(reason).endswith("Y stage firmware fault: NO_SPEED_PULSES")):
            try:
                self.y_control.hold("y_no_speed_pulses")
                self.y_control.backend.send("YDISARM")
                self.z_control.backend.stop()
                self.hold_sent = False
                self._hold_arm_joints(self.backend.read_joints(), "y_no_speed_pulses")
                self.arrived = self.stopped = self.grab_done = False
                self.motion = self.grab_command = None
                self.samples.clear()
                self.motion_issue = "y_no_speed_pulses"
                self.y_interruption = dict(token=self.applied, probe=None, hold_position=None)
                self.get_logger().warning("Y SPEED pulses lost; held pending explicit Y recovery")
                return
            except Exception as exc:
                reason = f"Failed to hold after Y SPEED pulse loss: {exc}"
        super()._fault(reason)

    def _recover_y_stage(self, now):
        recovery = self.y_interruption
        old_token = recovery["token"]
        try:
            command, received = self.request
            token = (command["session"], command["cycle"], command["request"])
            lease_live = now - received <= self.mc["command_lease_sec"]
            if (self.hard_stop_requested or command["mode"] == "STOP"
                    or token[:2] != old_token[:2]
                    or recovery["probe"] is not None and (
                        not lease_live or not command.get("recover_y") or command["mode"] != "HOLD"
                        or token != recovery["authorized_token"])):
                raise RuntimeError("Y recovery authorization revoked")
            y = self.y_control.state = self.y_control.backend.tick(now)
            z = self.z_control.state = self.z_control.backend.tick(now)
            q = self.backend.read_joints()
            if not y or not z or not z["homed"]:
                raise RuntimeError("Fresh Y and referenced Z feedback is needed for Y recovery")
            if y["fault"] not in ("NONE", "NO_SPEED_PULSES"):
                raise RuntimeError("Unexpected Y firmware fault during recovery: " + y["fault"])
            self.diag.update(reason=self.motion_issue, measured_joints=list(q))
            if command["mode"] != "HOLD" or token[2] <= old_token[2] or not lease_live:
                self.y_recovery_ready = False
                self.samples.clear()
                return
            if self.applied != token:
                if recovery["probe"] is not None:
                    raise RuntimeError("Y recovery request changed during motion")
                self._enter(command)
                return
            self._hold_arm_joints(q, self.motion_issue)
            if recovery["probe"] is None:
                self._measure_stop(q, y["pulses"] * self.stage_cfg["m_per_pulse"],
                                   z["position_m"], time.monotonic())
                self.y_recovery_ready = bool(self.stopped and not y["enabled"]
                                             and y["fault"] == "NO_SPEED_PULSES")
                if self.y_recovery_ready and command.get("recover_y"):
                    recovery.update(probe=YDriveProbe(self.y_control.backend, self.y_control.sequence(), now),
                                    hold_position=np.r_[q, z["position_m"]], authorized_token=token)
                    self.stopped = self.y_recovery_ready = False
                return
            self.stopped = False
            if (z["busy"] or abs(z["position_m"] - recovery["hold_position"][3]) > self.mc["stop_linear_span_m"]
                    or np.max(abs(q - recovery["hold_position"][:3])) > self.mc["stop_joint_span_rad"]):
                raise RuntimeError("Arm or Z moved during Y recovery")
            if not recovery.get("home_deadline"):
                self.y_control.reason = recovery["probe"].state
                if recovery["probe"].step(y, now):
                    self.y_control.phase = "STARTUP"
                    self.y_control.automatic_home = True
                    self.y_control.started = None
                    self.y_control.home_attempted = self.y_control.release_attempted = False
                    recovery["home_deadline"] = now + self.mc["return_timeout_sec"]
                return
            if now >= recovery["home_deadline"] or y["fault"] != "NONE":
                raise RuntimeError("Y homing after recovery failed: " + y["fault"])
            if self.y_control.startup(now):
                self.y_interruption = None
                self.samples.clear()
                self.diag["reason"] = "y_home_restored"
                self.motion_issue = None
                self.get_logger().info("Y drive probe passed and Y origin verified")
        except Exception as exc:
            self.y_recovery_ready = False
            super()._fault(str(exc))
            self.y_interruption = None

    def _recover_dxl_hold(self, now):
        old_token, started = self.dxl_interruption
        recovery = self.mission_cfg.get("recovery", {})
        deadline = started + recovery.get("grab_wait_timeout_sec", recovery.get("wait_timeout_sec", 45.0))
        try:
            command, received = self.request
            token = (command["session"], command["cycle"], command["request"])
            if (self.hard_stop_requested or command["mode"] == "STOP"
                    or token[:2] != old_token[:2]
                    or now >= deadline):
                raise RuntimeError("Q3 feedback recovery cancelled or timed out")
            self.y_control.poll(now)
            z_state = self.z_control.state = self.z_control.backend.tick(now)
            y, z = self.stage_position(), self.current_z()
            if y is None or not self.y_control.ready or not z_state or not z_state["homed"]:
                raise RuntimeError("Linear axis reference lost during Q3 feedback recovery")
            if (command["mode"] != "HOLD" or token[2] <= old_token[2]
                    or now - received > self.mc["command_lease_sec"]):
                self.samples.clear()
                return
            if self.applied != token:
                self._enter(command)
                # Do not count a report received before the new stop requests.
                return
            if (self.y_control.state["received"] < self.move_started
                    or z_state["received_monotonic"] < self.move_started):
                self.samples.clear()
                return
            q = self.backend.stopped_feedback_after_dxl_loss(hold_q3=not self.samples)
            self.dxl_missing_since = None
            if q is None:
                self.samples.clear()
                return
            self._measure_stop(q, y, z, time.monotonic())
            if not self.stopped:
                return
            self.stopped = False
            latest, received = self.request
            now = time.monotonic()
            if (self.hard_stop_requested or latest["mode"] != "HOLD"
                    or (latest["session"], latest["cycle"], latest["request"]) != token
                    or now >= deadline or now - received > self.mc["command_lease_sec"]):
                self.samples.clear()
                return
            self.backend.hold_after_dxl_loss(q)
            self.last_command = list(q)
            self.last_velocity = [0., 0., 0.]
            self.hold_sent = True
            self.dxl_interruption = None
            self.samples.clear()
            self.diag.update(reason="dxl_measured_hold_restored", measured_joints=list(q))
            self.get_logger().info("Q3 feedback restored and arm holding measured positions")
        except DynamixelFeedbackLost:
            self.samples.clear()
            self.stopped = False
            observed_at = time.monotonic()
            if getattr(self, "dxl_missing_since", None) is None:
                self.dxl_missing_since = now
            if observed_at - self.dxl_missing_since >= recovery.get("dxl_feedback_fault_sec", 5.0):
                self.dxl_interruption = None
                self._fault("Q3 feedback did not recover within the configured fault window")
        except Exception as exc:
            self.dxl_interruption = None
            self._fault(str(exc))

    def _grab_y_pending(self, target, measured, tolerance_pulses, now):
        """Drive the Y endpoint and confirm its independent measured stop."""
        stage = self.y_control
        state = stage.state
        fence = self.grab_y_stop_fence
        if fence is not None and fence.ready(state, now):
            self.grab_y_stop_fence = None
        # In particular, STOPPING needs to run to completion without a new
        # goal. IDLE telemetry from before our own YSTOP is fenced above.
        waiting_for_stop = self.grab_y_stop_fence is not None or state["phase"] not in (0, 1)
        target_pulses = round(target / stage.cfg["m_per_pulse"])
        within = abs(target_pulses - state["position_pulses"]) <= tolerance_pulses
        moving = state["phase"] == 1 or state["direction"] != 0
        if not waiting_for_stop and within and not moving and not stage.goal_active:
            stage.hold("grab_y_retreat_complete")
            self.grab_y = measured
            self.grab_y_motion_active = False
            return False

        if waiting_for_stop:
            return True
        # A completed goal must be cleared even if coasting took Y outside
        # tolerance. Any correction starts only after the stop is confirmed.
        completed_goal = stage.goal_active and not moving and state["reason"] == "TARGET_STOP_COMMAND"
        if within or completed_goal:
            had_goal = stage.goal_active
            stage.hold("grab_y_waiting_for_stop")
            if not had_goal:
                stage.backend.send("YSTOP")
            self.grab_y_stop_fence = YStopFence(state, now, stage.cfg["settle_sec"])
        else:
            stage.command(target, now)
        return True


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
