"""Patrol extension. Near harvest owns arm requests only during GRABBING."""

import json
import math
import time
import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from harvest_task_pkg.patrol_supervisor import PatrolSupervisor


class GrabSupervisor(PatrolSupervisor):
    def __init__(self):
        super().__init__()
        self.grab_result = None
        self.grab_seen = None
        self.grab_base_origin = None
        self.grab_boot = None
        self.grab_health = None
        self.ee_health = None
        self.ee_home = None
        self.ee_home_sequence = 0
        self.ee_prepared_boot = None
        self.ee_enable_confirmed_stamp = None
        self.handover_wait_token = None
        self.handover_wait_started = None
        self.handover_wait_expired = False
        self.grab_recovery_command = None
        self.y_recovery_authorized = False
        self.ee_command_pub = self.create_publisher(String, "/ee_grab/command", 1)
        self.create_service(Trigger,"/patrol/grab_retry",self.retry_grab)
        self.create_service(Trigger, "/patrol/recover_y", self.recover_y)
        self.create_subscription(String, "/grab/state", self.receive_grab, 1)
        self.create_subscription(String, "/grab/state", self.receive_grab_health, 1)
        self.create_subscription(String, "/ee_grab/state", self.receive_ee_health, 1)

    def receive_grab_health(self, msg):
        try:
            d = json.loads(msg.data)
            if (not isinstance(d.get("boot_id"), str)
                    or not self.valid_stamp(d["stamp"], 0.6)
                    or not isinstance(d.get("phase"), str)):
                return
            self.grab_health = (d, time.monotonic())
            if self.state == "GRABBING" and self.grab_boot is not None and d["boot_id"] != self.grab_boot:
                self.recover_grab("grab process restarted")
        except (ValueError, KeyError, TypeError):
            return

    def receive_ee_health(self, msg):
        try:
            d = json.loads(msg.data)
            if (not isinstance(d.get("boot"), str)
                    or not self.valid_stamp(d["stamp"], 0.6)):
                return
            self.ee_health = (d, time.monotonic())
        except (ValueError, KeyError, TypeError):
            return

    def worker_ready(self, *, allow_fault=False):
        if self.grab_health is None:
            return False
        d, received = self.grab_health
        return (time.monotonic() - received < 0.6
                and self.valid_stamp(d.get("stamp"), 0.6)
                and (d.get("phase") in (
                    "WAIT_HANDOVER", "DONE", "EXHAUSTED", "TRUSS_SKIPPED",
                    "BLOCKED", "RESULT_UNKNOWN", "STOPPED"
                ) or (allow_fault and d.get("phase") == "FAULT")))

    def ee_ready(self):
        if self.ee_health is None:
            return False
        ee, ee_received = self.ee_health
        return (time.monotonic() - ee_received < 0.6
                and self.valid_stamp(ee.get("stamp"), 0.6)
                and ee.get("measurement_valid") is True
                and ee.get("fault") is None)

    def grab_ready(self):
        # An EE fault can leave the worker's previous request terminal. After
        # EE recovery, a new request may take ownership of that idle worker.
        return self.ee_ready() and self.worker_ready(allow_fault=True)

    def publish_ee_command(self, command):
        self.ee_command_pub.publish(String(data=json.dumps(dict(command, stamp=self.ros_time()))))

    def stop_ee_home(self):
        if self.ee_home is not None:
            self.publish_ee_command(dict(self.ee_home, op="stop"))
            self.ee_home = None
        self.ee_enable_confirmed_stamp = None

    def base_stopped(self):
        if self.state != "GRABBING" or self.mode != "navigation":
            return super().base_stopped()
        origin = self.grab_base_origin
        if origin is None or self.odom is None:
            return False
        sample, received = self.odom
        timeout = self.nc["odom_timeout_sec"]
        if (time.monotonic() - received > timeout or not self.valid_stamp(sample["stamp"], timeout)
                or sample["frame"] != origin["frame"]):
            return False
        x, y, yaw = sample["pose"]
        x0, y0, yaw0 = origin["pose"]
        if (math.hypot(x - x0, y - y0) > self.nc.get("grab_hold_displacement_m", 0.001)
                or abs(math.remainder(yaw - yaw0, 2 * math.pi)) >
                math.radians(self.nc.get("grab_hold_yaw_deg", 0.15))):
            return False
        # Small encoder excursions can alternate sign while the base stays
        # within the displacement bound. Repeated motion in one direction
        # still breaks the hold, even before that bound is crossed.
        translation = yaw_motion = unresolved = 0
        linear_limit = self.nc.get("grab_hold_linear_m_s", self.nc["stop_linear_m_s"])
        angular_limit = self.nc.get("grab_hold_angular_rad_s", self.nc["stop_angular_rad_s"])
        for recent in reversed(self.odom_history):
            if recent["stamp"] < origin["stamp"] or sample["stamp"] - recent["stamp"] > 0.15:
                break
            if (recent["linear_m_s"] > 2 * linear_limit
                    or recent["angular_rad_s"] > 2 * angular_limit):
                return False
            if recent["linear_m_s"] > linear_limit or recent["angular_rad_s"] > angular_limit:
                linear = recent.get("longitudinal_m_s", 0.0)
                angular = recent.get("yaw_rate_rad_s", 0.0)
                linear_exceeded = abs(linear) > linear_limit
                yaw_exceeded = abs(angular) > angular_limit
                if linear_exceeded:
                    translation += 1 if linear > 0 else -1
                if yaw_exceeded:
                    yaw_motion += 1 if angular > 0 else -1
                if not linear_exceeded and not yaw_exceeded:
                    unresolved += 1
        return max(abs(translation), abs(yaw_motion)) + unresolved <= 1

    def transition(self, state, reason, mode=None, *, keep_request=False):
        if state != "RECOVERING":
            self.y_recovery_authorized = False
        if self.state in ("INITIALIZING", "RETURNING") and state != self.state:
            self.stop_ee_home()
        if self.grab_recovery_command is not None and state != "RECOVERING":
            self.publish_ee_command(dict(self.grab_recovery_command, op="stop"))
            self.grab_recovery_command = None
        if keep_request:
            super().transition(state, reason, mode, keep_request=True)
        else:
            super().transition(state, reason, mode)
        if state == "GRABBING":
            self.grab_base_origin = None if self.odom is None else self.odom[0]
            self.grab_result = None
            self.grab_boot = None if self.grab_health is None else self.grab_health[0]["boot_id"]
        if state == "HOLD" and str(reason).startswith("approach_complete;"):
            self.handover_wait_token = (self.session, self.cycle, self.request_id)
            self.handover_wait_started = time.monotonic()
            self.handover_wait_expired = False
        elif state != "HOLD":
            self.handover_wait_token = None
            self.handover_wait_started = None
            self.handover_wait_expired = False

    def finish_initialization(self, arm_ready):
        measurement_stamp = self.tracker[0].get("measurement_stamp")
        if not self.valid_stamp(measurement_stamp, self.pc["status_timeout_sec"]):
            if self.ee_home is not None:
                self.stop_ee_home()
            return False
        if not arm_ready:
            if self.ee_home is None:
                return False
            if self.ee_home["op"] == "home":
                self.stop_ee_home()
                return False
            # Enabling writes a hold at the measured EE position. A shared bus
            # delay may invalidate the arm stop window. Renew only that hold
            # until we have a new stop window and can authorize EE motion.
        if self.ee_health is None or not self.fresh(self.ee_health):
            if self.ee_home is not None:
                self.stop_ee_home()
            return False
        ee = self.ee_health[0]
        if ee.get("fault"):
            self.fault("ee_home_failed: " + ee["fault"])
            return False
        if self.ee_home is not None and self.ee_home["ee_boot"] != ee["boot"]:
            self.fault("ee_restarted_during_home")
            return False
        if self.ee_home is not None and self.ee_home["op"] == "home" and ee.get("requires_reenable"):
            self.stop_ee_home()
            return False
        if not self.ee_ready():
            return False
        if self.ee_home is None:
            self.ee_home_sequence += 1
            self.ee_home = dict(op="enable", ee_boot=ee["boot"],
                                token=f"{self.session}:{self.request_id}:ee_enable:{self.ee_home_sequence}")
            self.get_logger().info("Startup EE enable at measured position")
        elif ee.get("token") == self.ee_home["token"] and ee.get("done") and ee.get("enabled"):
            if self.ee_home["op"] == "home":
                self.ee_prepared_boot = ee["boot"]
                self.get_logger().info(f"Startup EE home confirmed at {ee.get('degrees')} deg")
                return True
            if self.ee_enable_confirmed_stamp is None:
                self.ee_enable_confirmed_stamp = ee["stamp"]
            stop_window = self.cfg["mechanism"]["stop_window_sec"]
            if arm_ready and measurement_stamp >= self.ee_enable_confirmed_stamp + stop_window:
                self.ee_home = dict(op="home", ee_boot=ee["boot"],
                                    token=f"{self.session}:{self.request_id}:ee_home:{self.ee_home_sequence}")
                self.get_logger().info(f"Startup EE homing from {ee.get('degrees')} deg")
        self.publish_ee_command(self.ee_home)
        return False

    def finish_return(self, arm_ready):
        if self.recovery is None or self.recovery["kind"] != "grab_return":
            return True
        if self.finish_initialization(arm_ready):
            self.navigation_event("recovery_complete", kind="grab_return",
                                  attempt=self.recovery["attempt"])
            self.recovery = None
            return True
        return False

    def recover_grab(self, reason, *, check_feedback=False):
        if not self.rc["enabled"]:
            self.fault(reason)
            return
        self.report("grab_interrupted", reason)
        self.begin_recovery(reason, "grab_return", "RETURNING", "RETURN")
        if check_feedback and self.state == "RECOVERING":
            self.recovery["check_feedback"] = True

    def fault(self, reason):
        if self.rc["enabled"] and self.state == "GRABBING" and reason == "straight_odom_stale":
            self.recover_grab(reason)
            return
        if (self.recovery is not None and self.recovery["kind"] == "grab_return"
                and self.state == "RETURNING" and reason in (
                    "tracker_state_stale", "motor_measurement_stale", "wheel_odometry_stale",
                    "mission_command_lease_expired",
                    "base_moved_during_owned_mechanism_motion")):
            self.recovery = None
            self.recover_grab(reason)
            return
        super().fault(reason)

    def step_recovery(self, now):
        recovery = self.recovery
        if recovery is not None and recovery["kind"] == "y_drive":
            self.step_y_recovery(now, recovery)
            return
        if recovery is None or recovery["kind"] != "grab_return":
            return super().step_recovery(now)
        self.cancel_navigation()
        if now - recovery["started"] >= self.rc.get("grab_wait_timeout_sec", self.rc["wait_timeout_sec"]):
            self.recovery_required("grab_recovery_timeout: " + recovery["reason"])
            return
        self.step_grab_return(recovery)

    def step_y_recovery(self, now, recovery):
        self.cancel_navigation()
        if not self.y_recovery_authorized:
            return
        if (not self.base_stopped() or not self.nav_idle() or not self.fresh(self.tracker)
                or not self.ee_ready()):
            self.fault("Y recovery interrupted: base stop, tracker or EE feedback lost")
            return
        if now - recovery["started"] >= self.cfg["mechanism"]["return_timeout_sec"] + 15.0:
            self.fault("Y recovery timed out")
            return
        tracker = self.tracker[0]
        if (self.expected_tracker("HOLD") and tracker.get("homed_y") and tracker.get("stopped")
                and not tracker.get("motion_issue") and not tracker.get("fault")):
            self.y_recovery_authorized = False
            recovery.update(kind="grab_return", started=now, check_feedback=True,
                            phase="waiting_for_measured_stop")
            self.transition("RECOVERING", "Y origin verified; confirm hold and return to exploration",
                            "HOLD")

    def recover_y(self, request, response):
        recovery = self.recovery
        tracker = self.tracker[0] if self.fresh(self.tracker) else {}
        response.success = bool(self.state == "RECOVERING" and recovery is not None
                                and recovery["kind"] == "y_drive" and not self.y_recovery_authorized
                                and self.expected_tracker("HOLD") and tracker.get("y_recovery_ready")
                                and self.base_stopped() and self.nav_idle() and self.worker_ready(allow_fault=True)
                                and self.ee_ready() and not self.ee_health[0].get("enabled"))
        if response.success:
            self.y_recovery_authorized = True
            recovery.update(started=time.monotonic(), phase="probing_and_homing_y")
            self.transition("RECOVERING", "operator authorized Y drive probe and homing", "HOLD")
        response.message = ("accepted; watch /patrol/state" if response.success
                            else "requires pending Y fault recovery, measured stop, and idle EE")
        return response

    def step_grab_return(self, recovery):
        if self.tracker is not None and self.tracker[0].get("motion_issue") == "dxl_feedback_interrupted":
            recovery["check_feedback"] = True
        measured = (self.expected_tracker("HOLD") and self.tracker[0].get("stopped")
                    and not self.tracker[0].get("recovering_dxl_feedback")
                    and self.valid_stamp(self.tracker[0].get("measurement_stamp"),
                                         self.pc["status_timeout_sec"]))
        base_stable = self.base_stopped()
        if base_stable and self.mode == "navigation":
            latest = self.odom[0]
            x, y, yaw = latest["pose"]
            base_stable = all(
                math.hypot(x - sample["pose"][0], y - sample["pose"][1]) <= 0.003
                and abs(math.remainder(yaw - sample["pose"][2], 2 * math.pi)) <= math.radians(0.6)
                and sample["frame"] == latest["frame"]
                for sample in self.odom_history
                if latest["stamp"] - sample["stamp"] <= self.nc["stop_confirm_sec"]
            )
        if not (measured and base_stable and self.nav_idle()):
            recovery.pop("feedback_still", None)
            if self.grab_recovery_command is not None:
                self.recovery_required("measured stop lost during EE backoff")
            return
        # Wait for the worker to relinquish its old request before commanding EE.
        if not self.worker_ready(allow_fault=True) or not self.fresh(self.ee_health):
            recovery.pop("feedback_still", None)
            return
        ee = self.ee_health[0]
        if not ee.get("measurement_valid"):
            recovery.pop("feedback_still", None)
            return
        if ee.get("boot") != self.ee_prepared_boot:
            self.recovery_required("EE restarted during grab recovery")
            return
        if ee.get("fault"):
            if not ee.get("stall_recovery_available"):
                self.recovery_required("EE fault requires inspection: " + ee["fault"])
                return
            if self.grab_recovery_command is None:
                self.grab_recovery_command = dict(op="recover_stall", ee_boot=ee["boot"],
                    token=f"{self.session}:{self.request_id}:ee_backoff")
                self.get_logger().warning("EE stall recovery: back off affected axes under measured arm and base hold")
            recovery["phase"] = "unloading_ee"
            self.publish_ee_command(self.grab_recovery_command)
            return
        if recovery.get("check_feedback") and not self.grab_feedback_stable(recovery, ee):
            return
        if self.grab_recovery_command is not None and not (
                ee.get("token") == self.grab_recovery_command["token"] and ee.get("done")):
            return
        if self.straight and self.straight.fault_reason == "straight_odom_stale":
            self.straight.clear_fault()
        self.remember_selected_target("failed")
        if recovery.get("prepare_only"):
            self.preparing_initialization = True
            self.recovery = None
            self.transition("INITIALIZING", "Y origin restored; return to startup preparation", "RETURN")
            return
        self.transition("RETURNING", "grab recovery: home arm and stages, then reset EE and resume patrol",
                        "RETURN")

    def grab_feedback_stable(self, recovery, ee):
        stamp = ee.get("measurement_stamp")
        degrees = ee.get("degrees")
        if (ee.get("enabled") is not False or ee.get("recovering_telemetry") or not degrees
                or not self.valid_stamp(stamp, self.pc["status_timeout_sec"])):
            recovery.pop("feedback_still", None)
            return False
        previous = recovery.get("feedback_still")
        if (previous is None or stamp < previous[1]
                or max(abs(a - b) for a, b in zip(previous[3], degrees)) > 1.0):
            recovery["feedback_still"] = (stamp, stamp, 1, tuple(degrees))
            return False
        started, last, count, reference = previous
        if stamp > last:
            count += 1
            recovery["feedback_still"] = (started, stamp, count, reference)
        return count >= self.rc["fresh_samples"] and stamp - started >= self.rc["stable_sec"]

    def auxiliary_start_ready(self):
        return self.grab_ready() and self.ee_health[0]["boot"] == self.ee_prepared_boot

    def service(self, name, response):
        if name == "start" and not self.worker_ready():
            response.success = False
            response.message = "grab_harvest heartbeat unavailable; no motion started"
            return response
        return super().service(name, response)

    def retry_grab(self,request,response):
        response.success=bool(self.state=='HOLD' and self.expected_tracker('HOLD')
            and self.tracker[0].get('stopped') and self.base_stopped() and self.nav_idle()
            and not self.tracker[0].get('fault') and self.grab_ready())
        if response.success:
            self.transition('GRABBING','explicit near-harvest retry','GRAB')
        response.message='accepted' if response.success else 'requires fresh measured HOLD'
        return response

    def receive_grab(self, msg):
        try:
            d = json.loads(msg.data)
            if (
                self.state == "GRABBING"
                and d.get("session") == self.session
                and d.get("cycle") == self.cycle
                and d.get("request") == self.request_id
                and self.valid_stamp(d["stamp"], 0.5)
                and (self.grab_boot is None or d.get("boot_id") == self.grab_boot)
            ):
                self.grab_boot = d.get("boot_id")
                self.grab_result = (d, time.monotonic())
        except (ValueError, KeyError, TypeError):
            pass

    def step(self, now):
        if (self.rc["enabled"] and self.fresh(self.tracker)
                and self.tracker[0].get("motion_issue") == "y_no_speed_pulses"
                and not self.tracker[0].get("fault")
                and self.state not in ("IDLE", "STOPPED", "FAULT", "RECOVERY_REQUIRED")
                and (self.recovery is None or self.recovery["kind"] != "y_drive")):
            prepare_only = (self.state in ("PREPARING_SEARCH", "READY_TO_START")
                            or self.state == "INITIALIZING" and self.preparing_initialization)
            if self.state != "RECOVERING":
                self.begin_recovery("Y SPEED pulses missing; call /patrol/recover_y",
                                    "y_drive", "RETURNING", "RETURN")
            elif self.recovery is not None:
                self.recovery.update(kind="y_drive", reason="Y SPEED pulses missing")
            if self.recovery is not None and self.recovery["kind"] == "y_drive":
                self.recovery.update(phase="waiting_for_y_recovery_request", prepare_only=prepare_only)
        elif (self.rc["enabled"] and self.fresh(self.tracker)
              and self.tracker[0].get("motion_issue") == "dxl_feedback_interrupted"
              and not self.tracker[0].get("fault")
              and self.state not in ("IDLE", "STOPPED", "FAULT", "RECOVERING", "RECOVERY_REQUIRED")):
            prepare_only = (self.state in ("PREPARING_SEARCH", "READY_TO_START")
                            or self.state == "INITIALIZING" and self.preparing_initialization)
            self.recover_grab("Q3 feedback interrupted", check_feedback=True)
            if self.recovery is not None:
                self.recovery["prepare_only"] = prepare_only
        if self.state == "IDLE" and (self.pending_start or self.pending_prepare) and not self.worker_ready():
            return
        if self.state != "GRABBING":
            super().step(now)
            token = (self.session, self.cycle)
            if (
                self.state == "HOLD"
                and self.reason.startswith("approach_complete;")
                and self.grab_seen != token
                and self.expected_tracker("HOLD")
                and self.tracker[0]["stopped"]
                and self.grab_ready()
            ):
                self.grab_seen = token
                self.transition(
                    "GRABBING", "two-finger near harvest owns arm and linear axes", "GRAB"
                )
            elif (
                self.state == "HOLD"
                and self.reason.startswith("approach_complete;")
                and self.expected_tracker("HOLD")
                and self.tracker[0]["stopped"]
                and not self.grab_ready()
            ):
                token = (self.session, self.cycle, self.request_id)
                if self.handover_wait_token != token or self.handover_wait_started is None:
                    self.handover_wait_token = token
                    self.handover_wait_started = now
                    self.handover_wait_expired = False
                if (not self.handover_wait_expired
                        and now - self.handover_wait_started >= 1.0):
                    missing = ("grab_harvest" if not self.worker_ready() else "EE")
                    self.handover_wait_expired = True
                    self.report(
                        "grab_handover_timeout",
                        missing + " state did not arrive within 1s; arm remains held",
                    )
                    self.get_logger().warning(
                        "near-harvest handover delayed; retaining HOLD while waiting for fresh feedback"
                    )
                if now - self.handover_wait_started >= self.rc["wait_timeout_sec"]:
                    self.recover_grab("EE or harvest worker unavailable at handover")
            return
        self.cancel_navigation()
        if (len(self.get_publishers_info_by_topic(self.nc["output_velocity_topic"])) > 1
                or self.straight and (
                    len(self.get_publishers_info_by_topic("/crawler_pwms")) > 1
                    or len(self.get_publishers_info_by_topic(self.nc["odom_topic"])) > 1)):
            self.fault("competing crawler publisher during grab")
            return
        if not self.base_stopped():
            sample, received = self.odom if self.odom is not None else (None, None)
            self.get_logger().warning(
                f"Base hold lost: odom={sample}, "
                f"receive_age_sec={None if received is None else now - received}, "
                f"origin={self.grab_base_origin}"
            )
            self.recover_grab("base_moved_during_grab")
            return
        if self.tracker is not None and self.tracker[0].get("fault"):
            self.fault("grab_tracker_unavailable")
            return
        if not self.fresh(self.tracker):
            self.recover_grab("grab tracker feedback delayed", check_feedback=True)
            return
        if self.tracker[0].get("expired_mission_request") == [self.session, self.cycle, self.request_id]:
            self.recover_grab("mission_command_lease_expired")
            return
        if self.grab_result is None:
            if now - self.started > 3:
                self.recover_grab("grab process did not acknowledge")
            return
        d, received = self.grab_result
        if self.ee_health is not None and self.ee_health[0].get("hold_feedback_pending"):
            self.recover_grab("EE feedback interrupted during harvest", check_feedback=True)
            return
        if now - received > self.pc["status_timeout_sec"]:
            self.recover_grab("grab heartbeat lost")
        elif d.get("phase") in ("BLOCKED", "RESULT_UNKNOWN", "FAULT"):
            self.recover_grab("grab " + d["phase"] + ": " + d.get("reason", ""))
        elif d.get("phase") == "STOPPED" and d.get("reason") in (
                "supervisor heartbeat expired", "base not stopped"):
            self.recover_grab(d["reason"])
        elif d.get("phase") in (
            "DONE",
            "STOPPED",
        ):
            self.report("grab_" + d["phase"].lower(), d.get("reason", ""))
            self.transition(
                "HOLD", "grab " + d["phase"] + "; c returns to patrol", "HOLD"
            )
        elif d.get("phase") == "EXHAUSTED":
            self.remember_selected_target("approach_checked")
            self.report("truss_exhausted", d.get("reason", "no ripe fruit remains"))
            self.transition(
                "RETURNING",
                "EE reset complete; home mechanism and resume saved patrol position",
                "RETURN",
            )
        elif d.get("phase") == "TRUSS_SKIPPED":
            self.remember_selected_target("failed")
            self.report("truss_view_search_exhausted", d.get("reason", "no feasible entry"))
            self.transition(
                "RETURNING",
                "view search exhausted; home mechanism and resume saved patrol position",
                "RETURN",
            )

    def destroy_node(self):
        if rclpy.ok():
            self.stop_ee_home()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GrabSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
