"""RGB-D near-harvest state machine, using the existing camera owner."""

import json
import math
import time
import uuid
from collections import OrderedDict
from dataclasses import replace
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from multiprocessing import get_context
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from std_msgs.msg import String
from sensor_msgs.msg import Image, CameraInfo
import tf2_ros
from ament_index_python.packages import get_package_share_directory
from arm_controller_pkg.modules.ik_solver_arm3 import InverseKinematicsSolver
from vision_pkg.hook.node import HookObserver
from .geometry import FingerGeometry
from . import worker
from vision_pkg.hook.mapping import Evidence
from .planner import tool_rotation


class GrabHarvest(Node):
    receive = HookObserver.receive
    register = HookObserver.register

    def __init__(self):
        super().__init__("grab_harvest")
        share = Path(get_package_share_directory("vision_pkg"))
        for k, v in dict(
            config_file=str(share / "config/grab_harvest.yaml"),
            tracking_config="",
            backend="sim",
            fixed_frame="tracking_base",
            camera_frame="d405_color_optical",
            allow_camera_local=False,
            timing_warning_ms=100.0,
            timing_log_period_sec=1.0,
        ).items():
            self.declare_parameter(k, v)
        self.path = Path(self.get_parameter("config_file").value)
        from .settings import load

        self.cfg, mesh = load(self.path)
        self.robot = yaml.safe_load(
            Path(self.get_parameter("tracking_config").value).read_text()
        )
        self.solver = InverseKinematicsSolver(
            dict(
                self.robot["ik_solver_params"],
                joint_limits_deg=self.robot["joint_limits_deg"],
            )
        )
        self.geometry = FingerGeometry(self.cfg, mesh)
        self.sim = self.get_parameter("backend").value == "sim"
        self.source = "ros"
        self.evidence = Evidence(
            dict(fusion_window_sec=12.0, max_views=24, perception={})
        )
        self.pipeline = SimpleNamespace(evidence=self.evidence)
        self.last_fusion = 0.0
        self.bridge = CvBridge()
        self.cache = OrderedDict()
        self.pending_frame = None
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        self.control = None
        self.received = 0.0
        self.ee = None
        self.ee_received = 0.0
        self.motion = None
        self.motion_received = 0.0
        self.last_adapt_stamp = None
        self.still_since_stamp = None
        self.phase = "WAIT_HANDOVER"
        self.reason = "fresh stopped approach required"
        self.boot_id = uuid.uuid4().hex
        self.seen_safe_state = False
        self.token = None
        self.session_token = None
        self.selected = None
        self.selected_world = None
        self.fruit_reference = None
        self.replan_target_world = None
        self.entry_replans = 0
        self.plan = None
        self.entry_start = None
        self.retreat_pull_result = None
        self.retreat_motion = None
        self.grasp_retries = 0
        self.grasp_retry_waypoint = None
        self.plan_metadata = {}
        self.route = []
        self.index = 0
        self.sequence = 0
        self.ee_command = None
        self.arm_command = None
        self.started = time.monotonic()
        self.fruit_count = 0
        self.attempts = 0
        self.front_camera = None
        self.truss_centres = []
        self.excluded = []
        self.frame = None
        self.last_processed = 0.0
        self._timing_steps = {}
        self._tick_seq = 0
        self._last_tick_mono = None
        self._last_timing_log = 0.0
        self._slow_tick_count = 0
        self._async_job_started = None
        self._async_job_kind = None
        self.mesh = mesh
        self.pool = None
        self.new_pool()
        self.scene = 0
        self.approach_scene = None
        self.fusion_pose = None
        self.entry_job = None
        self.entry_wait_started = None
        self.entry_pending = False
        self.last_entry_check = 0.0
        self.job = None
        self.fusion_job = None
        self.approach_fusion = None
        self.sweep_job = None
        self.sweep_token = None
        self.pub = self.create_publisher(String, "/grab/state", 1)
        self.timing_pub = self.create_publisher(String, "/grab/timing", 20)
        self.ee_pub = self.create_publisher(String, "/ee_grab/command", 1)
        self.arm_pub = self.create_publisher(String, "/grab/motion", 1)
        self.create_subscription(String, "/patrol/state", self.handover, 1)
        self.create_subscription(String, "/ee_grab/state", self.ee_state, 1)
        self.create_subscription(String, "/grab/motion_state", self.motion_state, 1)
        self.create_subscription(String, "/grab/key", self.key, 1)
        self.create_subscription(
            String,
            "/patrol/key",
            lambda m: self.stop("operator_stop") if m.data == " " else None,
            1,
        )
        for kind, topic, typ in [
            ("rgb", "rgb", Image),
            ("depth", "depth", Image),
            ("info", "camera_info", CameraInfo),
            ("packet", "detections", String),
        ]:
            self.create_subscription(
                typ,
                "/harvest_hook/input/" + topic,
                lambda msg, k=kind: self.receive(k, msg),
                2,
            )
        self.timer = self.create_timer(0.05, self.tick)

    def new_pool(self):
        if self.pool is not None:
            self.pool.shutdown(wait=False, cancel_futures=True)
        self.pool = ProcessPoolExecutor(
            max_workers=1, mp_context=get_context("spawn"),
            initializer=worker.initialize, initargs=(self.cfg, self.mesh, self.robot),
        )

    def submit(self, op, frame, *args):
        self._mark_async_job(op)
        packed = None if frame is None else worker.pack_frame(frame)
        return self.pool.submit(worker.execute, self.scene, op, packed, args)

    def worker_result(self, job):
        result, error, diagnostics = job.result()
        if diagnostics["checks"]:
            self.get_logger().info(
                "SWEEP_DIAG=" + json.dumps(diagnostics, separators=(",", ":"), allow_nan=False)
            )
        if error is not None:
            raise ValueError(error)
        return result

    def new_scene(self):
        self.scene += 1
        self.last_fusion = 0.0
        self.fusion_pose = None

    def change(self, phase, reason):
        self.phase = phase
        self.reason = reason
        self.started = time.monotonic()
        if phase in ("OBSERVE", "SETTLE"):
            self.still_since_stamp = None
        if rclpy.ok():
            self.get_logger().info(phase + " " + reason)

    def _timed(self, name, callback, *args, **kwargs):
        start = time.perf_counter()
        try:
            return callback(*args, **kwargs)
        finally:
            self._timing_steps[name] = self._timing_steps.get(name, 0.0) + (
                time.perf_counter() - start
            ) * 1000.0

    def _mark_async_job(self, kind):
        self._async_job_started = time.monotonic()
        self._async_job_kind = kind

    def _timing_event(self, total_ms, interval_ms, callback_error=None):
        warning_ms = float(self.get_parameter("timing_warning_ms").value)
        slow = total_ms >= warning_ms or (
            interval_ms is not None and interval_ms >= warning_ms
        )
        self._slow_tick_count += int(slow)
        job_age_ms = (
            None if self._async_job_started is None
            else (time.monotonic() - self._async_job_started) * 1000.0
        )
        event = dict(
            stamp=self.get_clock().now().nanoseconds / 1e9,
            seq=self._tick_seq,
            phase=self.phase,
            total_ms=round(total_ms, 3),
            interval_ms=None if interval_ms is None else round(interval_ms, 3),
            steps_ms={k: round(v, 3) for k, v in self._timing_steps.items()},
            async_job=self._async_job_kind,
            async_job_age_ms=None if job_age_ms is None else round(job_age_ms, 3),
            slow=slow,
            error=callback_error,
        )
        self.timing_pub.publish(String(data=json.dumps(event, allow_nan=False)))
        now = time.monotonic()
        if slow:
            slowest = sorted(
                self._timing_steps.items(), key=lambda item: item[1], reverse=True
            )[:4]
            self.get_logger().warning(
                "slow grab tick total=%.1fms interval=%s phase=%s steps_ms=%s async=%s age_ms=%s"
                % (total_ms,
                   "n/a" if interval_ms is None else "%.1fms" % interval_ms,
                   self.phase, dict(slowest), self._async_job_kind,
                   event["async_job_age_ms"])
            )
        if now - self._last_timing_log >= float(
            self.get_parameter("timing_log_period_sec").value
        ):
            self._last_timing_log = now
            self.get_logger().info(
                "grab timing seq=%d phase=%s total=%.1fms interval=%s slow_ticks=%d"
                % (self._tick_seq, self.phase, total_ms,
                   "n/a" if interval_ms is None else "%.1fms" % interval_ms,
                   self._slow_tick_count)
            )
        self._tick_seq += 1

    def tick(self):
        start = time.perf_counter()
        mono = time.monotonic()
        interval_ms = (
            None if self._last_tick_mono is None
            else (mono - self._last_tick_mono) * 1000.0
        )
        self._last_tick_mono = mono
        self._timing_steps = {}
        callback_error = None
        try:
            self._tick_body()
        except Exception as exc:
            callback_error = type(exc).__name__ + ": " + str(exc)
            raise
        finally:
            total_ms = (time.perf_counter() - start) * 1000.0
            self._timing_steps["tick_unaccounted_ms"] = max(
                0.0, total_ms - sum(self._timing_steps.values())
            )
            self._timing_event(total_ms, interval_ms, callback_error)

    def handover(self, msg):
        try:
            d = json.loads(msg.data)
            if abs(self.get_clock().now().nanoseconds / 1e9 - d["stamp"]) > 0.5:
                return
            self.control = d
            self.received = time.monotonic()
            approach = (d["session"], d["cycle"])
            if d["state"] == "APPROACH" and self.approach_scene != approach:
                self.new_scene()
                self.approach_scene = approach
            if d["state"] != "GRABBING":
                self.seen_safe_state = True
                if self.phase not in (
                    "WAIT_HANDOVER",
                    "DONE",
                    "BLOCKED",
                    "RESULT_UNKNOWN",
                    "STOPPED",
                    "FAULT",
                ):
                    self.stop("mission ownership revoked")
                return
            if not self.seen_safe_state:
                self.change("BLOCKED", "new process requires a fresh approach handover")
                return
            token = (d["session"], d["cycle"], d["request"])
            if (
                token != self.session_token
                and (d.get("tracker") or {}).get("mode") == "GRAB"
                and d["tracker"].get("request") == d["request"]
            ):
                previous = self.session_token
                self.session_token = token
                if self.approach_scene != token[:2] or (previous and previous[:2] == token[:2]):
                    self.new_scene()
                else:
                    self.last_fusion = 0.0
                self.job = None
                self.sweep_job = None
                self.entry_job = None
                self.entry_pending = False
                self.last_adapt_stamp = None
                self.plan = None
                self.retreat_motion = None
                self.plan_metadata = {}
                self.selected_world = None
                self.fruit_reference = None
                self.replan_target_world = None
                self.entry_replans = 0
                self.last_entry_check = 0.0
                self.job_token = token
                self.excluded = []
                self.truss_centres = []
                self.fruit_count = 0
                self.attempts = 0
                self.front_camera = None
                self.ee_command = None
                self.arm_command = None
                self.change("CALIBRATION" if self.cfg.get("commissioning_mode",False) else "OBSERVE", "new approached truss")
        except (ValueError, KeyError, TypeError):
            pass

    def ee_state(self, msg):
        try:
            state = json.loads(msg.data)
            if abs(self.get_clock().now().nanoseconds / 1e9 - state["stamp"]) > 0.5:
                return
            if not isinstance(state.get("boot"), str):
                return
            degrees = state.get("degrees")
            if degrees is not None and (
                len(degrees) != 3 or not np.isfinite(degrees).all()
            ):
                return
            self.ee = state
            self.ee_received = time.monotonic()
        except (ValueError, KeyError, TypeError):
            return

    def motion_state(self, msg):
        try:
            state = json.loads(msg.data)
            if abs(self.get_clock().now().nanoseconds / 1e9 - state["stamp"]) > 0.5:
                return
            if type(state.get("done")) is not bool:
                return
            self.motion = state
            self.motion_received = time.monotonic()
        except (ValueError, KeyError, TypeError):
            return

    def key(self, msg):
        if msg.data == " ":
            self.stop("operator_stop")
        elif msg.data=="r" and self.phase=="CALIBRATION":
            from .settings import load
            self.cfg, self.mesh = load(self.path)
            self.new_pool()
            self.new_scene()
            self.change("OBSERVE","operator completed calibration; fresh observation")

    def stop(self, reason):
        self.new_scene()
        self.approach_scene = None
        for future in (self.job, self.entry_job, self.sweep_job):
            if future is not None:
                future.cancel()
        self.ee_command = dict(op="stop", token=str(uuid.uuid4()))
        self.arm_command = None
        self.change("STOPPED", reason)

    def ee_move(self, op, degrees=None):
        self.sequence += 1
        self.ee_command = dict(
            ee_boot=None if self.ee is None else self.ee.get("boot"),
            op=op,
            token=f"{self.boot_id}:{self.session_token}:{self.sequence}",
        )
        if degrees is not None:
            self.ee_command["degrees"] = list(degrees)

    def arm_move(self, waypoint):
        self.sequence += 1
        s = self.control
        retreat_fields = {}
        if "y_m" in waypoint:
            retreat_fields["y_m"] = waypoint["y_m"]
        if "purpose" in waypoint:
            retreat_fields["purpose"] = waypoint["purpose"]
        self.arm_command = dict(
            session=s["session"],
            cycle=s["cycle"],
            request=s["request"],
            tracker_boot=s["tracker"]["boot_id"],
            token=f"{self.boot_id}:{self.session_token}:{self.sequence}",
            joints=waypoint["joints"],
            z_m=waypoint["z_m"],
            **retreat_fields,
        )

    def arm_done(self):
        return (
            self.arm_command is not None
            and self.motion is not None
            and time.monotonic() - self.motion_received < 0.5
            and self.motion["token"] == self.arm_command["token"]
            and self.motion["done"]
        )

    def ee_done(self):
        return (
            self.ee_command is not None
            and self.ee is not None
            and time.monotonic() - self.ee_received < 0.5
            and self.ee["token"] == self.ee_command["token"]
            and self.ee["done"]
        )

    def observe_result(self, result):
        self.truss_centres = result.get("truss_centres", self.truss_centres)
        self.plan_metadata = result.get("metadata", {})
        self.fruit_reference = result.get("fruit_reference")
        if "plan" not in result:
            if result.get("centre_world") is not None:
                self.selected_world = result["centre_world"]
            elif result.get("reobserve_world") is not None:
                self.selected_world = result["reobserve_world"]
            if (result["reason"] == "no_confirmed_ripe_fruit"
                    and self.replan_target_world is None):
                self.change(
                    "DONE",
                    "no visible confirmed ripe fruit; occluded fruit remains unconfirmed",
                )
            else:
                self.reobserve(result["reason"])
            return
        self.plan = result["plan"]
        self.selected = result["fruit_index"]
        self.grasp_retries = 0
        self.grasp_retry_waypoint = None
        if self.replan_target_world is None:
            self.fruit_uid = uuid.uuid4().hex
        self.selected_world = self.plan["centre_world"]
        if self.replan_target_world is not None:
            self.replan_target_world = list(self.selected_world)
        self.route = self.plan["waypoints"]
        self.index = 0
        if not self.sim and not self.cfg["calibration_valid"]:
            self.change(
                "BLOCKED",
                "candidate available; verify hand-eye and grip-plane calibration before entry",
            )
            return
        if (self.ee is None or self.ee.get("degrees") is None
                or time.monotonic() - self.ee_received > 0.5):
            self.change("BLOCKED", "EE pose unavailable for opening sweep")
            return
        tracker = self.control["tracker"]
        self.entry_start = dict(
            joints=list(tracker["joints"]),
            y_m=float(tracker["y_m"]),
            z_m=float(tracker["z_m"]),
        )
        self.retreat_pull_result = None
        self.sweep_job = self.submit(
            "deploy", self.planning_frame(), tracker["joints"], tracker["y_m"],
            tracker["z_m"], self.ee["degrees"], self.plan["degrees"], self.fruit_reference,
        )
        self.sweep_token = self.session_token
        self.change("OPEN_PLANNING", "certify opening and roll deployment")

    def begin_opening(self):
        if not self.ee or not self.ee.get("enabled"):
            self.ee_move("enable")
            self.change("ENABLING", "hold measured EE position before opening")
        else:
            self.ee_move("move", self.plan["degrees"])
            self.change("OPENING", f"open to {self.plan['gap_m'] * 1000.0:.1f} mm")

    def reobserve(self, reason):
        if self.attempts >= self.cfg["maximum_reobservations"] or self.control is None:
            self.change("BLOCKED", "no feasible entry after bounded views; " + reason)
            return
        tracker = self.control["tracker"]
        angle = self.cfg["reobserve_angles_deg"][self.attempts]
        self.attempts += 1
        if self.selected_world is None:
            self.change(
                "BLOCKED", "no registered fruit centre for reobservation; " + reason
            )
            return
        self.get_logger().info("near-harvest reobservation requested: " + reason)
        self.sweep_job = self.submit(
            "orbit", self.planning_frame(), tracker["joints"], tracker["y_m"],
            tracker["z_m"], self.selected_world, self.front_camera, angle,
            (self.ee or {}).get("degrees") or [180.0, 180.0, 180.0],
            self.fruit_reference,
        )
        self.sweep_token = self.session_token
        self.change("VIEW_PLANNING", "certify view " + str(angle) + "deg")

    def planning_frame(self):
        return replace(self.frame, metadata={**self.frame.metadata, **self.plan_metadata})

    def recent_target_visible(self, centre, now):
        if (self.frame is None
                or now - self.last_processed > self.cfg["maximum_observation_age_sec"]):
            return False
        local = (np.asarray(centre) - self.frame.t_map_camera[:3, 3]) @ self.frame.t_map_camera[:3, :3]
        if local[2] <= 0.02:
            return False
        fx, fy, cx, cy = self.frame.intr
        u, v = local[:2] / local[2] * [fx, fy] + [cx, cy]
        matches = 0
        for detection in self.frame.detections:
            if str(detection.get("class_name", "")).lower() != "tomato":
                continue
            x0, y0, x1, y1 = detection["box"]
            matches += x0 - 12 <= u <= x1 + 12 and y0 - 12 <= v <= y1 + 12
        return matches == 1

    def advance_entry(self, now):
        if not self.entry_pending:
            if not self.arm_done():
                return
            self.index += 1
            self.entry_wait_started = now
            self.entry_pending = True
        at_end = self.index == len(self.route)
        if (not at_end and self.entry_job is None and now - self.last_entry_check < 0.25
                and now - self.last_processed < self.cfg["maximum_observation_age_sec"]):
            self.arm_move(self.route[self.index])
            self.entry_pending = False
            return
        if self.entry_job is not None and self.entry_job.done():
            result = self.worker_result(self.entry_job)
            self.entry_job = None
            result_age = now - self.entry_capture_received
            if result is not None and result.get("replan_required"):
                if result_age <= self.cfg.get("entry_result_valid_sec", 15.0):
                    self.begin_entry_replan_return(
                        result["centre_world"],
                        "fruit moved %.1f mm from last update / %.1f mm from plan"
                        % (result["shift_mm"], result["shift_from_plan_mm"]),
                    )
                    return
            elif (result is not None and result_age <= self.cfg.get("entry_result_valid_sec", 15.0)
                    and self.recent_target_visible(result["centre"], now)):
                degrees = result["degrees"]
                gap = result["gap_m"]
                changed = degrees != self.plan["degrees"]
                self.route[self.index:] = result["route"]
                self.selected_world = result["centre"]
                self.fruit_reference = result["fruit_reference"]
                self.selected = self.fruit_reference["detection_index"]
                self.plan.update(
                    degrees=degrees, diameter_m=result["diameter_m"], gap_m=gap,
                    opening_margin_m=result["opening_margin_m"],
                )
                self.last_entry_check = now
                if result["widen"]:
                    self.get_logger().info(
                        f"Fruit shifted {result['shift_mm']:.1f} mm. "
                        f"Corrected remaining entry with a {gap * 1000.0:.1f} mm gap."
                    )
                if changed:
                    self.ee_move("move", degrees)
                    self.change("ENTRY_OPENING", "wait for updated finger opening")
                    return
                self.continue_entry()
                return
        elif self.entry_job is None and self.frame is not None and (
            now - self.last_processed <= self.cfg["maximum_observation_age_sec"]
            and self.frame.stamp != self.last_adapt_stamp
        ):
            self.last_adapt_stamp = self.frame.stamp
            self.entry_capture_received = now - max(0.0, self.get_clock().now().nanoseconds / 1e9 - self.frame.stamp)
            self.entry_job = self.submit(
                "entry", self.planning_frame(), self.route[self.index:], self.plan,
                self.selected_world, self.control["tracker"], self.ee["degrees"],
                self.fruit_reference,
            )
        if now - self.entry_wait_started > self.cfg.get("entry_reobserve_timeout_sec", 8.0):
            self.begin_entry_replan_return(
                self.selected_world, "no recent unambiguous fruit observation during entry"
            )

    def begin_entry_replan_return(self, centre_world, reason):
        """Retrace the reached entry waypoints before observing again."""
        centre = np.asarray(centre_world, dtype=float)
        if centre.shape != (3,) or not np.isfinite(centre).all():
            raise ValueError("shifted fruit has no valid centre for replan")
        self.selected_world = centre.tolist()
        self.replan_target_world = centre.tolist()

        # In ENTERING, index is the next waypoint; index-1 is the last reached
        # point. Reverse the certified prefix and finish at the saved start.
        return_route = list(reversed(self.route[:self.index]))
        if self.entry_start is not None:
            home = dict(
                joints=list(self.entry_start["joints"]),
                z_m=float(self.entry_start["z_m"]),
            )
            if not return_route:
                return_route.append(home)
            else:
                last = return_route[-1]
                if (np.max(np.abs(np.asarray(last["joints"]) - home["joints"])) > 1e-4
                        or abs(float(last["z_m"]) - home["z_m"]) > 1e-4):
                    return_route.append(home)
        if not return_route:
            raise ValueError("entry route history unavailable for recovery")

        self.route = return_route
        self.index = 0
        self.entry_pending = False
        if self.entry_job is not None:
            self.entry_job.cancel()
            self.entry_job = None
        self.last_adapt_stamp = None
        self.arm_move(self.route[0])
        self.change(
            "ENTRY_REPLAN_RETURN",
            reason + "; retracing to entry start before replan",
        )

    def continue_entry(self):
        self.entry_pending = False
        if self.index < len(self.route):
            self.arm_move(self.route[self.index])
            return
        tracker = self.control["tracker"]
        self.pull_start_pose = self.solver.forward_kinematics(tracker["joints"])
        self.pull_start_y = tracker["y_m"]
        self.retreat_motion = None
        self.sweep_job = self.submit(
            "retreat", None, tracker["joints"], tracker["y_m"],
            tracker["z_m"], self.entry_start,
        )
        self.sweep_token = self.session_token
        self.change("RETREAT_PRECHECK", "check 50 mm reverse pull and saved entry-pose return before closing")

    def _tick_body(self):
        now = time.monotonic()
        stamp = self.get_clock().now().nanoseconds / 1e9
        try:
            if self.fusion_job is not None and self.fusion_job[0].done():
                job, scene = self.fusion_job
                self.fusion_job = None
                map_ms, add_ms = self.worker_result(job) if scene == self.scene else (0.0, 0.0)
                if scene == self.scene and (
                    job is not self.approach_fusion
                    or (self.control and self.control["state"] == "APPROACH")
                ):
                    self.last_fusion = time.monotonic()
                self._timing_steps["fusion_worker_total_ms"] = map_ms + add_ms
                self.get_logger().info(
                    "pointcloud fusion completed map=%.1fms evidence=%.1fms" % (map_ms, add_ms)
                )
                if self._async_job_kind == "fusion":
                    self._async_job_started = None
                    self._async_job_kind = None
            if self.pending_frame is not None:
                fresh = self.pending_frame
                self.pending_frame = None
                if (
                    -0.05
                    <= stamp - fresh.stamp
                    <= self.cfg["maximum_observation_age_sec"]
                ):
                    registered = self._timed("register_pending_frame", self.register, fresh)
                    if registered is not None:
                        self.frame = registered
                        self.last_processed = now
                        if (self.control and self.control["state"] == "APPROACH"
                            and self.control.get("base_stopped") and now - self.received < 0.6
                            and self.fusion_job is None and now - self.last_fusion >= 1.5):
                            position = registered.t_map_camera[:3, 3]
                            if self.fusion_pose is None or np.linalg.norm(
                                self.fusion_pose - position
                            ) >= 0.012:
                                self.fusion_pose = position.copy()
                                self.fusion_job = (self.submit(
                                    "fusion", self.planning_frame(),
                                    (self.ee or {}).get("degrees"),
                                    False,  # register_tomatoes
                                ), self.scene)
                                self.approach_fusion = self.fusion_job[0]
                    elif self.phase == "WAIT_HANDOVER":
                        self.frame = fresh
            active = (
                self.control is not None
                and self.control["state"] == "GRABBING"
                and now - self.received < 0.6
            )
            if active and self.phase not in (
                "WAIT_HANDOVER",
                "BLOCKED",
                "DONE",
                "RESULT_UNKNOWN",
                "STOPPED",
                "FAULT",
            ):
                if not self.control.get("base_stopped") or not self.control.get(
                    "navigation_idle"
                ):
                    self.stop("base not stopped")
                elif self.ee and self.ee.get("fault"):
                    self.change("FAULT", self.ee["fault"])
                    self.arm_command = None
                elif self.motion and self.motion.get("error") and (
                    self.motion.get("session"), self.motion.get("cycle"), self.motion.get("request")
                ) == self.session_token:
                    self.change("BLOCKED", self.motion["error"])
                    self.arm_command = None
                if self.phase == "REOBSERVE_RETRY":
                    self.reobserve(self.reason)
                if self.phase in ("OBSERVE", "SETTLE"):
                    stopped = self.control["tracker"].get("stopped", False)
                    if not stopped:
                        self.still_since_stamp = None
                    elif self.still_since_stamp is None:
                        self.still_since_stamp = stamp
                    settled_frame = (
                        self.still_since_stamp is not None
                        and self.frame is not None
                        and self.frame.metadata.get("registered_pose")
                        and self.frame.stamp - self.still_since_stamp >= self.cfg["capture_stable_sec"]
                        and -0.05 <= stamp - self.frame.stamp <= self.cfg["maximum_observation_age_sec"]
                    )
                    if (
                        self.phase == "SETTLE"
                        and now - self.started < self.cfg["settling_sec"]
                    ):
                        pass
                    elif (
                        self.last_fusion == 0.0 and self.fusion_job is None
                        and settled_frame
                    ):
                        self.fusion_job = (self.submit(
                            "fusion", self.planning_frame(), (self.ee or {}).get("degrees")
                        ), self.scene)
                    elif (
                        self.last_fusion > 0.0 and self.job is None
                        and self.fusion_job is None
                        and settled_frame
                    ):
                        self.job_token = self.session_token
                        self.observation_tracker = self.control["tracker"]
                        self.job = self.submit(
                            "analyse", self.planning_frame(), self.control.copy(),
                            self.truss_centres, self.excluded, self.replan_target_world,
                        )
                    elif self.job is not None and self.job.done():
                        result = self._timed("analyse_result", self.worker_result, self.job)
                        self._timing_steps["analyse_wall_ms"] = (
                            0.0 if self._async_job_started is None else
                            (time.monotonic() - self._async_job_started) * 1000.0
                        )
                        self.job = None
                        self._async_job_started = None
                        self._async_job_kind = None
                        if self.job_token == self.session_token:
                            tracker = self.control["tracker"]
                            old = self.observation_tracker
                            if (not tracker.get("stopped")
                                or np.max(np.abs(np.asarray(tracker["joints"]) - old["joints"])) > 0.01
                                or any(abs(tracker[k] - old[k]) > 0.002 for k in ("y_m", "z_m"))):
                                self.new_scene()
                            elif now - self.last_processed < self.cfg["maximum_observation_age_sec"]:
                                self.observe_result(result)
                elif (
                    self.phase == "OPEN_PLANNING"
                    and self.sweep_job is not None
                    and self.sweep_job.done()
                ):
                    self._timed("sweep_result", self.worker_result, self.sweep_job)
                    self._timing_steps["sweep_wall_ms"] = (
                        0.0 if self._async_job_started is None else
                        (time.monotonic() - self._async_job_started) * 1000.0
                    )
                    self.sweep_job = None
                    self._async_job_started = None
                    self._async_job_kind = None
                    if self.sweep_token == self.session_token:
                        self.begin_opening()
                elif self.phase == "ENABLING" and self.ee_done():
                    self.ee_move("move", self.plan["degrees"])
                    self.change("OPENING", "measured opening")
                elif self.phase == "ENTRY_OPENING" and self.ee_done():
                    self.change("ENTERING", "updated opening reached")
                    self.entry_wait_started = now
                    self.last_entry_check = 0.0
                    self.advance_entry(now)
                elif self.phase == "OPENING" and self.ee_done():
                    self.arm_move(self.route[0])
                    self.change("ENTERING", "observed entry")
                elif self.phase == "ENTERING":
                    if not self.ee or not self.ee.get("degrees") or now - self.ee_received > 0.5:
                        raise ValueError("EE measured pose stale during entry")
                    self.advance_entry(now)
                elif self.phase == "ENTRY_REPLAN_RETURN" and self.arm_done():
                    self.index += 1
                    if self.index < len(self.route):
                        self.arm_move(self.route[self.index])
                    else:
                        self.arm_command = None
                        self.route = []
                        self.index = 0
                        self.entry_start = None
                        self.plan = None
                        self.entry_pending = False
                        self.entry_job = None
                        self.last_adapt_stamp = None
                        self.new_scene()
                        if self.entry_replans >= self.cfg["maximum_entry_replans"]:
                            self.change("BLOCKED", "returned to entry start; entry replan limit reached")
                        else:
                            self.entry_replans += 1
                            self.attempts = 0
                            self.front_camera = None
                            self.change("SETTLE", "at entry start; reobserve and replan the same fruit")
                elif self.phase in (
                    "VIEW_MOVING",
                    "RETREATING",
                    "RESTORING_RELEASE_POSE",
                    "RETURNING_ENTRY_START",
                    "RELEASING_YAW",
                ):
                    if self.arm_done():
                        self.index += 1
                        if self.index < len(self.route):
                            self.arm_move(self.route[self.index])
                        elif self.phase == "VIEW_MOVING":
                            self.arm_command = None
                            self.last_fusion = 0.0
                            self.change("SETTLE", "capture stopped new view")
                        elif self.phase == "RETREATING":
                            self.record_retreat_pull()
                            self.prepare_release()
                        elif self.phase == "RELEASING_YAW":
                            self.ee_move("move", [180.0, 150.0, 210.0])
                            self.change("RELEASING", "open over net")
                        elif self.phase == "RESTORING_RELEASE_POSE":
                            self.route = [self.return_waypoint]
                            self.index = 0
                            self.arm_move(self.route[0])
                            self.change("RETURNING_ENTRY_START", "release posture restored; return to saved entry start")
                        else:
                            self.record_entry_return()
                            self.arm_command = None
                            (
                                self.change(
                                    "DONE", "configured fruit-count limit reached"
                                )
                                if self.fruit_count >= self.cfg["maximum_fruit_count"]
                                else self.change("SETTLE", "reobserve moved truss")
                            )
                elif (self.phase == "RETREAT_PRECHECK" and self.sweep_job.done()
                      and self.recent_target_visible(self.selected_world, now)):
                    retreat_plan = self.worker_result(self.sweep_job)
                    self.pull_waypoint = retreat_plan["pull_waypoint"]
                    self.return_waypoint = retreat_plan["return_waypoint"]
                    self.retreat_motion = dict(
                        requested_m=retreat_plan["requested_m"],
                        target_m=retreat_plan["planned_m"],
                        initial_pull_m=retreat_plan["planned_m"],
                        pull_stage_travel_m=retreat_plan["pull_stage_travel_m"],
                        restore_stage_travel_m=retreat_plan["restore_stage_travel_m"],
                        stage_used=retreat_plan["stage_used"],
                        measured_m=None,
                        return_pose_joints=retreat_plan["return_pose_joints"],
                    )
                    self.get_logger().info(
                        "retreat plan: reverse-entry pull %.1fmm in one segment, then release and return to entry pose; Y pull=%.1fmm restore=%.1fmm stage=%s"
                        % (self.retreat_motion["requested_m"] * 1000,
                           self.retreat_motion["pull_stage_travel_m"] * 1000,
                           self.retreat_motion["restore_stage_travel_m"] * 1000,
                           self.retreat_motion["stage_used"])
                    )
                    self._async_job_kind = None
                    self._async_job_started = None
                    self.sweep_job = None
                    self.ee_move("grasp", [self.plan["degrees"][0], 192.0, 168.0])
                    self.change("GRASPING", "individual finger contact")
                elif self.phase == "GRASPING" and self.ee_done():
                    contacts = self.ee.get("contact", [False, False, False])
                    bilateral_contact = (
                        isinstance(contacts, list) and len(contacts) == 3
                        and bool(contacts[1]) and bool(contacts[2])
                    )
                    if bilateral_contact:
                        self.route = [self.pull_waypoint]
                        self.index = 0
                        self.arm_move(self.route[0])
                        self.change(
                            "RETREATING",
                            "bilateral finger load detected; pull opposite entry before releasing",
                        )
                    elif self.grasp_retries < self.cfg["grasp_no_contact_retries"]:
                        next_z = float(self.route[-1]["z_m"]) + self.cfg["grasp_retry_lift_m"]
                        z_limits = self.robot.get("z_tracking", {})
                        z_max = float(z_limits.get("max_position_m", 0.450))
                        if next_z > z_max:
                            self.change(
                                "BLOCKED",
                                "no finger load; 5 mm re-grasp lift would exceed Z maximum",
                            )
                        else:
                            self.grasp_retries += 1
                            self.grasp_retry_waypoint = dict(
                                self.route[-1], z_m=next_z
                            )
                            self.ee_move("move", self.plan["degrees"])
                            current = self.ee.get("current_ma")
                            self.change(
                                "GRASP_RETRY_OPENING",
                                "no bilateral finger load (current_ma=%s); opening before %d mm lift retry %d/%d"
                                % (current, round(self.cfg["grasp_retry_lift_m"] * 1000),
                                   self.grasp_retries, self.cfg["grasp_no_contact_retries"]),
                            )
                    else:
                        self.change(
                            "BLOCKED",
                            "no bilateral finger load after %d re-grasp attempt(s); pull not started"
                            % self.grasp_retries,
                        )
                elif self.phase == "GRASP_RETRY_OPENING" and self.ee_done():
                    self.arm_move(self.grasp_retry_waypoint)
                    self.change(
                        "GRASP_RETRY_RAISING",
                        "gripper open; raise 5 mm before re-grasp",
                    )
                elif self.phase == "GRASP_RETRY_RAISING" and self.arm_done():
                    self.ee_move(
                        "grasp", [self.plan["degrees"][0], 192.0, 168.0]
                    )
                    self.change(
                        "GRASPING",
                        "re-grasp after 5 mm upward correction %d/%d"
                        % (self.grasp_retries, self.cfg["grasp_no_contact_retries"]),
                    )
                elif (
                    self.phase == "VIEW_PLANNING"
                    and self.sweep_job is not None
                    and self.sweep_job.done()
                ):
                    result = self._timed("sweep_result", self.worker_result, self.sweep_job)
                    self._timing_steps["sweep_wall_ms"] = (
                        0.0 if self._async_job_started is None else
                        (time.monotonic() - self._async_job_started) * 1000.0
                    )
                    self.sweep_job = None
                    self._async_job_started = None
                    self._async_job_kind = None
                    if self.sweep_token == self.session_token:
                        if not self.sim and not self.cfg["calibration_valid"]:
                            raise ValueError(
                                "view motion requires verified hand-eye calibration"
                            )
                        self.route, self.front_camera = result
                        self.index = 0
                        self.arm_move(self.route[0])
                        self.change("VIEW_MOVING", "certified observation sweep")
                elif self.phase == "RELEASING" and self.ee_done():
                    self.excluded.append(self.selected_world)
                    self.fruit_count += 1
                    self.replan_target_world = None
                    self.entry_replans = 0
                    self.new_scene()
                    self.route = [self.pre_release_pose]
                    self.index = 0
                    self.arm_move(self.route[0])
                    self.change("RESTORING_RELEASE_POSE", "fruit released; restore yaw at the pull endpoint")
                limit = float(self.cfg.get(
                    "commissioning_timeout_sec" if self.phase == "CALIBRATION"
                    else "phase_timeout_sec", 180.0
                ))
                if self.phase == "RETREATING":
                    limit = float(self.cfg.get("retreat_timeout_sec", limit))
                if now - self.started > limit:
                    raise ValueError("harvest phase timeout: " + self.phase)
            elif self.phase not in (
                "WAIT_HANDOVER",
                "BLOCKED",
                "DONE",
                "RESULT_UNKNOWN",
                "STOPPED",
                "FAULT",
            ):
                self.stop("supervisor heartbeat expired")
            if self.phase in ("STOPPED", "FAULT", "BLOCKED", "RESULT_UNKNOWN", "DONE"):
                self.arm_command = None
                if self.ee_command and self.ee_command["op"] != "stop":
                    self.ee_move("stop")
            if self.ee_command:
                self._timed(
                    "ee_command_publish",
                    self.ee_pub.publish,
                    String(data=json.dumps(dict(self.ee_command, stamp=stamp))),
                )
                if self.ee_command["op"]=="stop":self.ee_command=None
            if self.arm_command and active:
                self._timed(
                    "arm_command_publish",
                    self.arm_pub.publish,
                    String(data=json.dumps(dict(self.arm_command, stamp=stamp))),
                )
        except (ValueError, RuntimeError, KeyError, TypeError, OverflowError) as exc:
            if isinstance(exc, BrokenProcessPool):
                self.new_pool()
            self.fusion_job = None
            retry = (
                self.phase == "VIEW_PLANNING"
                and self.attempts < self.cfg["maximum_reobservations"]
            )
            if not retry:
                self.new_scene()
            self.change("REOBSERVE_RETRY" if retry else "BLOCKED", str(exc))
            self.arm_command = None
            self.ee_move("stop")
        payload = dict(
            stamp=self.get_clock().now().nanoseconds / 1e9,
            boot_id=self.boot_id,
            frame_id=self.get_parameter("fixed_frame").value,
            capture_stamp=None if self.frame is None else self.frame.stamp,
            phase_elapsed_sec=max(0.0, now - self.started),
            phase=self.phase,
            reason=self.reason,
            fruit_id=getattr(self, "fruit_uid", None),
            detection_index=self.selected,
            session=None if not self.control else self.control["session"],
            cycle=None if not self.control else self.control["cycle"],
            request=None if not self.control else self.control["request"],
            fruit_count=self.fruit_count,
            plan=self.plan,
            planning_job=self._async_job_kind,
            retreat=self.retreat_motion,
            entry_progress=self.index,
            finger_opening_m=(
                self.geometry.measured_gap(
                    self.ee["degrees"],
                    depth=None if self.plan is None else self.plan["grasp_depth_m"],
                )
                if self.ee and self.ee.get("degrees") and now - self.ee_received < 0.5
                else None
            ),
            detachment="unconfirmed",
            ripeness_selection="ripe_only" if self.cfg.get("require_ripe",True) else "dummy_trial_override",
        )
        self._timed(
            "grab_state_publish",
            self.pub.publish,
            String(data=json.dumps(payload, allow_nan=False)),
        )

    def prepare_release(self):
        self.arm_command = None
        if not self.sim and not self.cfg["release_calibration_valid"]:
            self.change(
                "RESULT_UNKNOWN",
                "retracted; verify held fruit and ID05 release sweep before opening",
            )
            return
        q = np.array(self.control["tracker"]["joints"])
        self.pre_release_pose = dict(
            joints=q.tolist(),
            z_m=self.control["tracker"]["z_m"],
            purpose="release",
        )
        target = math.radians(self.cfg["release_motor_deg"] - 180) + math.radians(
            self.robot["can_mixed_backend"]["q3"]["angle_trim_deg"]
        )
        waypoint = q.copy()
        waypoint[2] = target
        if np.any(waypoint < self.solver.limits[:, 0]) or np.any(
            waypoint > self.solver.limits[:, 1]
        ):
            raise ValueError("release joint limit")
        # Send one endpoint command so ID05 moves directly to the configured
        # release angle instead of stepping through intermediate yaw targets.
        self.route = [
            dict(
                joints=waypoint.tolist(),
                z_m=self.control["tracker"]["z_m"],
                purpose="release",
            )
        ]
        self.index = 0
        self.arm_move(self.route[0])
        self.change("RELEASING_YAW", "move ID05 to release pose at the pull endpoint")

    def record_entry_return(self):
        tracker = self.control["tracker"]
        home_q = np.asarray(self.entry_start["joints"], dtype=float)
        home_joint_error_deg = np.degrees(np.asarray(tracker["joints"]) - home_q).tolist()
        home_y_error_m = float(tracker["y_m"] - self.entry_start["y_m"])
        home_z_error_m = float(tracker["z_m"] - self.entry_start["z_m"])
        self.retreat_motion.update(
            return_home_joint_error_deg=home_joint_error_deg,
            return_home_y_error_m=home_y_error_m,
            return_home_z_error_m=home_z_error_m,
        )
        self.get_logger().info(
            "returned to entry-start pose; q error deg=%s Y error=%.1fmm Z error=%.1fmm"
            % (np.round(home_joint_error_deg, 2).tolist(),
               1000 * home_y_error_m, 1000 * home_z_error_m)
        )

    def record_retreat_pull(self):
        """Record the first, single-command reverse-entry pull endpoint."""
        if self.retreat_pull_result is not None:
            return
        tracker = self.control["tracker"]
        q = np.asarray(tracker["joints"], dtype=float)
        pose = self.solver.forward_kinematics(q)
        displacement = np.asarray(pose[:2]) - self.pull_start_pose[:2]
        displacement[1] += float(tracker["y_m"]) - self.pull_start_y
        forward = tool_rotation(
            self.pull_start_pose[2], self.robot["target"]["camera_reference_yaw_deg"]
        )[:2, 1]
        measured = float(-displacement @ forward)
        lateral = float(np.linalg.norm(displacement + measured * forward))
        self.retreat_pull_result = dict(measured_m=measured, cross_track_m=lateral)
        self.retreat_motion.update(
            measured_m=measured,
            cross_track_m=lateral,
        )
        self.get_logger().info(
            "reverse-entry pull complete: measured=%.1fmm target=%.1fmm cross-track=%.1fmm"
            % (1000 * measured, 1000 * self.retreat_motion["initial_pull_m"], 1000 * lateral)
        )



def main(args=None):
    rclpy.init(args=args)
    node = GrabHarvest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop("shutdown")
        node.pool.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
