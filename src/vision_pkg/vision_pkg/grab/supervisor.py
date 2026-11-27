"""Patrol extension. Near harvest owns arm requests only during GRABBING."""

import json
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
        self.grab_boot = None
        self.grab_health = None
        self.ee_health = None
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
                    "WAIT_HANDOVER", "DONE", "BLOCKED", "RESULT_UNKNOWN", "STOPPED"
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
            self.grab_result=None
            self.transition('GRABBING','explicit near-harvest retry','GRAB')
        response.message='accepted' if response.success else 'requires fresh measured HOLD'
        return response

    def receive_grab(self, msg):
        try:
            d = json.loads(msg.data)
            if (
                d.get("session") == self.session
                and d.get("cycle") == self.cycle
                and d.get("request") == self.request_id
                and self.valid_stamp(d["stamp"], 0.5)
            ):
                if (
                    self.grab_boot is not None
                    and d.get("boot_id") != self.grab_boot
                    and self.state == "GRABBING"
                ):
                    self.transition(
                        "HOLD",
                        "grab process restarted; explicit recovery required",
                        "HOLD",
                    )
                    return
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
                and self.grab_ready()
            ):
                self.grab_seen = token
                self.transition(
                    "GRABBING", "two-finger near harvest owns arm; Y held", "GRAB"
                )
                self.grab_result = None
            elif (
                self.state == "HOLD"
                and self.reason.startswith("approach_complete;")
                and self.expected_tracker("HOLD")
                and self.tracker[0]["stopped"]
                and not self.grab_ready()
            ):
                missing = (
                    "grab_harvest heartbeat unavailable"
                    if not self.worker_ready()
                    else "EE measured feedback unavailable"
                )
                self.transition(
                    "HOLD", missing + "; near-harvest handoff blocked", "HOLD"
                )
            return
        self.cancel_navigation()
        if not self.base_stopped():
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
