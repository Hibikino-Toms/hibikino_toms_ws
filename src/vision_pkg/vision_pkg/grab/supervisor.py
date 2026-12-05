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
        self.ee_enable_confirmed_stamp = None
        self.handover_wait_token = None
        self.handover_wait_started = None
        self.handover_wait_expired = False
        self.ee_command_pub = self.create_publisher(String, "/ee_grab/command", 1)
        self.create_service(Trigger,"/patrol/grab_retry",self.retry_grab)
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
                self.transition(
                    "HOLD",
                    "grab process restarted; explicit recovery required",
                    "HOLD",
                )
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

    def worker_ready(self):
        if self.grab_health is None:
            return False
        d, received = self.grab_health
        return (time.monotonic() - received < 0.6
                and self.valid_stamp(d.get("stamp"), 0.6)
                and d.get("phase") in (
                    "WAIT_HANDOVER", "DONE", "EXHAUSTED", "TRUSS_SKIPPED",
                    "BLOCKED", "RESULT_UNKNOWN", "STOPPED"
                ))

    def ee_ready(self):
        if self.ee_health is None:
            return False
        ee, ee_received = self.ee_health
        return (time.monotonic() - ee_received < 0.6
                and self.valid_stamp(ee.get("stamp"), 0.6)
                and ee.get("measurement_valid") is True
                and ee.get("fault") is None)

    def grab_ready(self):
        return self.worker_ready() and self.ee_ready()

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
        if (math.hypot(x - x0, y - y0) > 0.001
                or abs(math.remainder(yaw - yaw0, 2 * math.pi)) > math.radians(0.15)):
            return False
        # The base has already passed the stationary handover. Tolerate a
        # single small encoder pulse while still detecting drift and stale data.
        excursions = 0
        for recent in reversed(self.odom_history):
            if recent["stamp"] < origin["stamp"] or sample["stamp"] - recent["stamp"] > 0.15:
                break
            if (recent["linear_m_s"] > 2 * self.nc["stop_linear_m_s"]
                    or recent["angular_rad_s"] > 2 * self.nc["stop_angular_rad_s"]):
                return False
            if not recent["stopped"]:
                excursions += 1
        return excursions <= 1

    def transition(self, state, reason, mode=None):
        if self.state == "INITIALIZING" and state != "INITIALIZING":
            self.stop_ee_home()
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
                self.fault("arm_measurement_stale_during_ee_initialization")
            return False
        if not arm_ready:
            if self.ee_home is None:
                return False
            if self.ee_home["op"] == "home":
                self.fault("arm_stop_lost_during_ee_home")
                return False
            # Enabling writes a hold at the measured EE position. A shared bus
            # delay may invalidate the arm stop window. Renew only that hold
            # until we have a new stop window and can authorize EE motion.
        if self.ee_health is None or not self.fresh(self.ee_health):
            if self.ee_home is not None:
                self.fault("ee_feedback_lost_during_home")
            return False
        ee = self.ee_health[0]
        if ee.get("fault"):
            self.fault("ee_home_failed: " + ee["fault"])
            return False
        if self.ee_home is not None and self.ee_home["ee_boot"] != ee["boot"]:
            self.fault("ee_restarted_during_home")
            return False
        if not self.ee_ready():
            return False
        if self.ee_home is None:
            self.ee_home = dict(op="enable", ee_boot=ee["boot"],
                                token=f"{self.session}:{self.request_id}:ee_enable")
            self.get_logger().info("Startup EE enable at measured position")
        elif ee.get("token") == self.ee_home["token"] and ee.get("done") and ee.get("enabled"):
            if self.ee_home["op"] == "home":
                self.get_logger().info(f"Startup EE home confirmed at {ee.get('degrees')} deg")
                return True
            if self.ee_enable_confirmed_stamp is None:
                self.ee_enable_confirmed_stamp = ee["stamp"]
            stop_window = self.cfg["mechanism"]["stop_window_sec"]
            if arm_ready and measurement_stamp >= self.ee_enable_confirmed_stamp + stop_window:
                self.ee_home = dict(op="home", ee_boot=ee["boot"],
                                    token=f"{self.session}:{self.request_id}:ee_home")
                self.get_logger().info(f"Startup EE homing from {ee.get('degrees')} deg")
        self.publish_ee_command(self.ee_home)
        return False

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
        if self.state == "IDLE" and self.pending_start and not self.worker_ready():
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
                and not self.handover_wait_expired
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
                        "near-harvest handover timed out after 1s; preserved approach HOLD reason"
                    )
            return
        self.cancel_navigation()
        if not self.base_stopped():
            sample, received = self.odom if self.odom is not None else (None, None)
            self.get_logger().warning(
                f"Base hold lost: odom={sample}, "
                f"receive_age_sec={None if received is None else now - received}, "
                f"origin={self.grab_base_origin}"
            )
            self.fault("base_moved_during_grab")
            return
        if not self.fresh(self.tracker) or self.tracker[0].get("fault"):
            self.fault("grab_tracker_unavailable")
            return
        if self.grab_result is None:
            if now - self.started > 3:
                self.transition(
                    "HOLD", "grab process did not acknowledge; c returns", "HOLD"
                )
            return
        d, received = self.grab_result
        if now - received > 0.8:
            self.transition(
                "HOLD", "grab heartbeat lost; explicit restart required", "HOLD"
            )
        elif d.get("phase") in (
            "DONE",
            "BLOCKED",
            "RESULT_UNKNOWN",
            "STOPPED",
            "FAULT",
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
            self.remember_selected_target("approach_checked")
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
