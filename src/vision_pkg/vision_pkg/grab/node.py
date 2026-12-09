"""RGB-D near-harvest state machine, using the existing camera owner."""

import json
import math
import time
import uuid
from collections import OrderedDict, deque
from dataclasses import replace
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from multiprocessing import get_context
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import yaml
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from cv_bridge import CvBridge
from std_msgs.msg import String
from sensor_msgs.msg import Image, CameraInfo
import tf2_ros
from ament_index_python.packages import get_package_share_directory
from arm_controller_pkg.modules.ik_solver_arm3 import InverseKinematicsSolver
from arm_controller_pkg.modules.joint_path import JointPath
from vision_pkg.hook.node import HookObserver
from .geometry import FingerGeometry, grasp_roll_target, is_stem_detection
from . import front_truss, worker
from vision_pkg.hook.mapping import Evidence
from .planner import tool_pose, tool_rotation


def _json_native(value):
    """Convert nested NumPy values to JSON-native Python objects."""
    if isinstance(value, np.ndarray):
        return _json_native(value.tolist())
    if isinstance(value, np.generic):
        return _json_native(value.item())
    if isinstance(value, dict):
        return {str(_json_native(key)): _json_native(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_native(item) for item in value]
    return value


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
            ee_arrival_deg=1.0,
            timing_warning_ms=100.0,
            timing_log_period_sec=1.0,
        ).items():
            self.declare_parameter(k, v)
        self.ee_arrival_deg = self.get_parameter("ee_arrival_deg").value
        if not math.isfinite(self.ee_arrival_deg) or self.ee_arrival_deg <= 0.0:
            raise ValueError("ee_arrival_deg must be finite and positive")
        self.path = Path(self.get_parameter("config_file").value)
        from .settings import load

        self.cfg, mesh = load(self.path)
        self.robot = yaml.safe_load(
            Path(self.get_parameter("tracking_config").value).read_text()
        )
        self.solver = InverseKinematicsSolver(
            dict(
                self.robot["ik_solver_params"],
                joint_limits_deg=self.robot.get(
                    "joint_command_limits_deg", self.robot["joint_limits_deg"]
                ),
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
        self.truss_center_world = None
        self.truss_side_origin_world = None
        self.side_retry_anchors = []
        self.fruit_reference = None
        self.fruit_selection_world = None
        self.replan_target_world = None
        self.entry_replans = 0
        self.plan = None
        self.entry_start = None
        self.truss_arrival_pose = None
        self.retreat_pull_result = None
        self.retreat_motion = None
        self.grasp_retries = 0
        self.grasp_retry_waypoint = None
        self.grasp_confidence = "unconfirmed"
        self.plan_metadata = {}
        self.route = []
        self.index = 0
        self.sequence = 0
        self.ee_command = None
        self.arm_command = None
        self.started = time.monotonic()
        self.fruit_count = 0
        self.view_angles_tried = set()
        self.entry_retry_view_pending = False
        self.front_camera = None
        self.front_collection = None
        self.front_frames = deque(maxlen=8)
        self.front_history = []
        self.front_total = 0
        self.front_last_stamp = -math.inf
        self.front_decided = False
        self.front_reference = None
        self.front_step = 0
        self.front_outbound = None
        self.front_return_needed = False
        shallow = self.cfg["front_truss"]["shallow_view_deg"]
        self.front_angles = (-45.0, -shallow, 45.0, shallow)
        self.truss_centres = []
        self.excluded = []
        self.deferred_fruits_by_view = {}
        self.set_search_view(0.0)
        self.prefer_front = False
        self.front_direct_pending = False
        self.alternative_probe_used = False
        self.frame = None
        self.recent_stem_frames = deque(maxlen=64)
        self.last_processed = 0.0
        self._timing_steps = {}
        self._entry_association_event = None
        self._entry_match_event = None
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
        self.entry_job_origin = None
        self.entry_status = None
        self.entry_wait_started = None
        self.entry_pending = False
        self.entry_stop_stamp = None
        self.entry_z_verified = False
        self.entry_z_before_grasp_correction = None
        self.entry_recovery_closing = False
        self.entry_grasp_confirmed = False
        self.entry_staging = None
        self.entry_legs = []
        self.reset_entry_visibility()
        self.entry_count_truss = 0
        self.no_ripe_frames = 0
        self.last_no_ripe_stamp = None
        self.reset_terminal_phase = "EXHAUSTED"
        self.reset_terminal_reason = ""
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
            self.match_receiver.close()
            self.match_sender.close()
        context = get_context("spawn")
        self.match_receiver, self.match_sender = context.Pipe(duplex=False)
        self.pool = ProcessPoolExecutor(
            max_workers=1, mp_context=context,
            initializer=worker.initialize,
            initargs=(self.cfg, self.mesh, self.robot, self.match_sender),
        )

    def submit(self, op, frame, *args):
        self._mark_async_job(op)
        if op == "orbit":
            tracker = self.observation_tracker or self.control["tracker"]
            frame = replace(frame, metadata={**frame.metadata, "view_stage_status": {
                "y_last_direction": tracker.get("y_last_direction", 0),
                "y_reversal_remaining_sec": tracker.get("y_reversal_remaining_sec", 0.0),
            }})
        packed = None if frame is None else worker.pack_frame(frame)
        if op in ("analyse", "front_scene", "grasp_clearance"):
            return self.pool.submit(worker.execute, self.scene, op, packed, args,
                                    self.pack_recent_stems(frame.stamp))
        return self.pool.submit(worker.execute, self.scene, op, packed, args)

    def pack_recent_stems(self, stamp):
        cutoff = stamp - self.cfg["grasp_stem_max_age_sec"]
        recent = [frame for frame in self.recent_stem_frames if cutoff <= frame.stamp < stamp]
        samples = np.linspace(0, len(recent) - 1, min(6, len(recent)), dtype=int)
        return [worker.pack_stem_frame(recent[i], self.cfg) for i in samples]

    def worker_result(self, job):
        result, error, diagnostics = job.result()
        if "entry_association" in diagnostics:
            observed = diagnostics["entry_association"]
            self._entry_association_event = dict(
                observed, fruit_id=self.fruit_uid,
                entry_progress=self.index,
                result_age_ms=(self.get_clock().now().nanoseconds / 1e9
                               - observed["capture_stamp"]) * 1000.0,
            )
        if (diagnostics["checks"] or "depth_filter_retry" in diagnostics.get("entry_association", {})
                or "fruit_selection" in diagnostics or "view_selection" in diagnostics
                or "deferred_fruit_matches" in diagnostics):
            self.get_logger().info(
                "SWEEP_DIAG=" + json.dumps(
                    _json_native(diagnostics), separators=(",", ":"), allow_nan=False
                )
            )
        if error is not None:
            raise ValueError(error)
        return result

    def new_scene(self):
        self.scene += 1
        self.recent_stem_frames.clear()
        self.last_fusion = 0.0
        self.fusion_pose = None
        self.no_ripe_frames = 0
        self.last_no_ripe_stamp = None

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
        if self._entry_match_event is not None:
            event["entry_match"] = self._entry_match_event
        if self._entry_association_event is not None:
            event["entry_association"] = self._entry_association_event
        self.timing_pub.publish(
            String(data=json.dumps(_json_native(event), allow_nan=False))
        )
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
        self._entry_association_event = None
        self._entry_match_event = None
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
            stamp = self.get_clock().now().nanoseconds / 1e9
            if abs(stamp - d["stamp"]) > 0.5:
                return
            self.control = d
            self.received = time.monotonic()
            approach = (d["session"], d["cycle"])
            if d["state"] == "APPROACH" and self.approach_scene != approach:
                self.new_scene()
                self.approach_scene = approach
                if self.front_collection != approach:
                    self.front_collection = approach
                    self.front_frames.clear()
                    self.front_history.clear()
                    self.front_total = 0
                    self.front_last_stamp = -math.inf
            if d["state"] != "GRABBING":
                self.seen_safe_state = True
                if self.phase not in (
                    "WAIT_HANDOVER",
                    "DONE",
                    "EXHAUSTED",
                    "TRUSS_SKIPPED",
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
            tracker = d.get("tracker") or {}
            if (
                token != self.session_token
                and tracker.get("mode") == "GRAB"
                and tracker.get("request") == d["request"]
            ):
                previous = self.session_token
                new_truss = previous is None or previous[:2] != token[:2]
                if new_truss:
                    # Capture the stopped approach pose before any view or entry moves.
                    measured_at = tracker.get("measurement_stamp")
                    if (not tracker.get("stopped") or measured_at is None
                            or not -0.05 <= stamp - measured_at <= 0.5):
                        return
                    joints = np.asarray(tracker["joints"], dtype=float)
                    y_m, z_m = float(tracker["y_m"]), float(tracker["z_m"])
                    if joints.shape != (3,) or not np.isfinite([*joints, y_m, z_m]).all():
                        return
                    self.truss_arrival_pose = dict(joints=joints.tolist(), y_m=y_m, z_m=z_m)
                self.session_token = token
                if self.approach_scene != token[:2] or (previous and previous[:2] == token[:2]):
                    self.new_scene()
                else:
                    self.last_fusion = 0.0
                self.job = None
                self.sweep_job = None
                self.clear_entry_preview()
                self.entry_pending = False
                self.last_adapt_stamp = None
                self.plan = None
                self.retreat_motion = None
                self.plan_metadata = {}
                self.selected_world = None
                self.truss_center_world = None
                self.truss_side_origin_world = None
                self.side_retry_anchors = []
                self.fruit_reference = None
                self.fruit_selection_world = None
                self.replan_target_world = None
                self.entry_replans = 0
                self.job_token = token
                self.excluded = []
                self.deferred_fruits_by_view.clear()
                self.set_search_view(0.0)
                self.prefer_front = False
                self.front_direct_pending = False
                self.alternative_probe_used = False
                self.truss_centres = []
                self.fruit_count = 0
                if new_truss:
                    self.entry_count_truss = 0
                    self.front_step = 0
                    self.front_decided = not self.cfg["front_truss"]["enabled"]
                else:
                    self.front_decided = True
                self.front_reference = None
                self.front_outbound = None
                self.front_return_needed = False
                self.view_angles_tried.clear()
                self.entry_retry_view_pending = False
                self.grasp_confidence = "unconfirmed"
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
        self.clear_entry_preview()
        for future in (self.job, self.sweep_job):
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

    def arm_move(self, waypoint, *, purpose=None):
        self.sequence += 1
        s = self.control
        retreat_fields = {}
        if "y_m" in waypoint:
            retreat_fields["y_m"] = waypoint["y_m"]
        purpose = waypoint.get("purpose") if purpose is None else purpose
        if purpose is not None:
            retreat_fields["purpose"] = purpose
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

    def arm_follow_path(self, start, route, purpose, *, view=None):
        if not route:
            raise ValueError("continuous arm path has no waypoints")
        path = [list(start), *[point["joints"] for point in route]]
        if any(abs(point["z_m"] - route[-1]["z_m"]) > 1e-6 for point in route):
            raise ValueError("continuous arm path must keep Z fixed")
        curve = JointPath(start, path[1:], self.solver.limits, smooth=True)
        self.arm_move(route[-1], purpose=purpose)
        self.arm_command["joint_path"] = path
        if view is not None and "y_m" in view:
            self.arm_command.update(
                y_m=view["y_m"], view_y_start_m=self.observation_tracker["y_m"],
                view_y_order=view["view_y_order"],
            )
        return curve

    def start_entry_z_stage(self):
        """Move only Z; keep the measured arm joints and Y stage unchanged."""
        if not self.route:
            raise ValueError("cannot start Z staging without a planned entry route")
        tracker = self.control["tracker"]
        self.arm_move(
            dict(joints=list(tracker["joints"]), z_m=float(self.route[0]["z_m"])),
            purpose="entry_z",
        )

    def arm_done(self):
        return (
            self.arm_command is not None
            and self.motion is not None
            and time.monotonic() - self.motion_received < 0.5
            and self.motion["token"] == self.arm_command["token"]
            and not self.motion.get("error")
            and self.motion["done"]
        )

    def path_progress(self):
        if (self.motion is not None and self.arm_command is not None
                and self.motion["token"] == self.arm_command["token"]
                and time.monotonic() - self.motion_received < 0.5):
            return self.motion.get("waypoint_index")
        return None

    def ee_done(self):
        return self.ee_feedback_current() and self.ee["done"]

    def ee_feedback_current(self):
        return (
            self.ee_command is not None
            and self.ee is not None
            and self.ee.get("measurement_valid", True)
            and not self.ee.get("recovering_telemetry", False)
            and time.monotonic() - self.ee_received < 0.5
            and self.ee["token"] == self.ee_command["token"]
        )

    def release_fingers_open(self):
        if not self.ee_feedback_current() or self.ee.get("degrees") is None:
            return False
        return bool(np.allclose(
            self.ee["degrees"][1:], self.ee_command["degrees"][1:],
            atol=self.ee_arrival_deg, rtol=0.0,
        ))

    def observe_result(self, result, capture_stamp):
        self.truss_centres = result.get("truss_centres", self.truss_centres)
        centre = result.get("truss_center_world")
        if centre is not None:
            self.truss_center_world = centre
            if self.truss_side_origin_world is None:
                self.truss_side_origin_world = centre
        self.plan_metadata = result.get("metadata", {})
        self.fruit_reference = result.get("fruit_reference")
        reason = result.get("reason")
        no_ripe = (
            reason in ("no_confirmed_ripe_fruit", "no_visible_fruit_after_harvest")
            and self.replan_target_world is None
        )
        if no_ripe:
            if self.last_no_ripe_stamp is None or capture_stamp > self.last_no_ripe_stamp:
                self.last_no_ripe_stamp = capture_stamp
                self.no_ripe_frames += 1
            if self.no_ripe_frames >= self.cfg["no_ripe_confirm_frames"]:
                reason = f"no remaining ripe fruit observed in {self.no_ripe_frames} frames"
                if any(self.deferred_fruits_by_view.values()):
                    self.reobserve(reason + "; fruit missed at a previous view")
                else:
                    self.begin_exhausted_reset(reason)
            return
        self.no_ripe_frames = 0
        self.last_no_ripe_stamp = None
        if "plan" not in result:
            if self.replan_target_world is not None:
                self.defer_current_fruit(result["reason"])
                self.change("SETTLE", "look for another ripe fruit")
                return
            shape_anchor = result.get("shape_reobserve_world")
            if shape_anchor is not None:
                self.selected_world = shape_anchor
                self.fruit_reference = None
            elif result.get("centre_world") is not None:
                self.selected_world = result["centre_world"]
            elif result.get("reobserve_world") is not None:
                self.selected_world = result["reobserve_world"]
            elif self.cfg.get("side_view_on_entry_retry", False):
                # The last harvested fruit is not a valid pivot for another view.
                self.selected_world = result.get("truss_center_world")
            self.reobserve(result["reason"], shape_retry=shape_anchor is not None,
                           preferred_world=shape_anchor or result.get("reobserve_world")
                           or result.get("centre_world"))
            return
        self.plan = result["plan"]
        self.selected = result["fruit_index"]
        self.get_logger().info(
            f"Fruit selection {self.plan['fruit_selection']} detection={self.selected} "
            f"height={self.plan['centre_world'][2] * 1000:.1f} mm "
            f"grasp_z_offset={self.plan.get('grasp_z_offset_m', 0.0) * 1000:+.1f} mm "
            f"grasp_lateral_offset={self.plan.get('grasp_lateral_offset_m', 0.0) * 1000:+.1f} mm "
            f"hand_to_surface={self.plan['hand_surface_distance_m'] * 1000:.1f} mm "
            f"entry_rank_cost={self.plan['fruit_selection_cost_m'] * 1000:.1f} mm "
            f"nearby_obstacle_voxels={self.plan['nearby_obstacle_voxels']} "
            f"nearby_stem_voxels={self.plan['nearby_stem_voxels']} "
            f"evaluated={self.plan['evaluated_fruit_count']}"
        )
        self.grasp_retries = 0
        self.grasp_retry_waypoint = None
        if self.replan_target_world is None:
            self.alternative_probe_used = False
            self.fruit_uid = uuid.uuid4().hex
            self.fruit_selection_world = list(self.plan["centre_world"])
        self.selected_world = self.plan["centre_world"]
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
        self.entry_staging = None
        if self.cfg.get("parallel_entry_staging_m", 0.0) > 0.0 and not self.ee["enabled"]:
            self.ee_move("enable")
            self.change("ENABLING", "hold measured EE position before staging")
        else:
            self.plan_opening()

    def plan_opening(self):
        tracker = self.control["tracker"]
        frame = self.planning_frame()
        self.entry_staging_ee = list(self.ee["degrees"])
        self.staging_capture_stamp = frame.stamp
        if self.cfg.get("parallel_entry_staging_m", 0.0) > 0.0:
            self.sweep_job = self.submit(
                "entry_staging", frame, tracker["joints"], tracker["y_m"],
                tracker["z_m"], self.entry_staging_ee, self.plan,
            )
        else:
            self.sweep_job = self.submit(
                "deploy", frame, tracker["joints"], tracker["y_m"],
                tracker["z_m"], self.entry_staging_ee, self.plan["degrees"], self.fruit_reference,
            )
        self.sweep_token = self.session_token
        self.change("OPEN_PLANNING", "certify opening and roll deployment")

    def begin_opening(self):
        if not self.ee or not self.ee.get("enabled"):
            self.ee_move("enable")
            self.change("ENABLING", "hold measured EE position before opening")
        else:
            self.ee_move("move", self.plan["degrees"])
            tracker = self.control["tracker"]
            if (self.entry_staging is not None
                    and -0.05 <= self.get_clock().now().nanoseconds / 1e9 - self.staging_capture_stamp
                    <= self.cfg["maximum_observation_age_sec"]
                    and tracker.get("stopped")
                    and self.entry_start_matches(self.entry_start, tracker)
                    and np.allclose(self.ee["degrees"], self.entry_staging_ee,
                                    atol=self.ee_arrival_deg, rtol=0)):
                self.start_planned_entry(self.entry_staging)
            else:
                self.change("OPENING", f"open to {self.plan['gap_m'] * 1000.0:.1f} mm")

    def start_planned_entry(self, staging=None):
        if self.entry_count_truss >= self.cfg["maximum_entries_per_truss"]:
            self.begin_exhausted_reset(
                "per-truss entry limit reached (%d)" % self.entry_count_truss
            )
            return
        self.entry_count_truss += 1
        self.index = 0
        self.clear_entry_preview()
        self.reset_entry_visibility()
        self.entry_pending = False
        self.last_adapt_stamp = None
        self.entry_stop_stamp = None
        self.entry_z_verified = False
        self.entry_z_before_grasp_correction = None
        self.entry_recovery_closing = False
        self.entry_legs.clear()
        if staging is None:
            self.start_entry_z_stage()
            reason = "XY held while Z moves to staging height"
        else:
            self.arm_move(staging, purpose="entry_staging")
            reason = (
                f"parallel staging Z={staging['z_m'] * 1000:.1f}mm "
                f"Y={staging.get('y_m', self.entry_start['y_m']) * 1000:.1f}mm "
                f"q_deg={np.degrees(staging['joints']).round(1).tolist()} "
                f"ee_deg={self.plan['degrees']}"
            )
        self.change("ENTERING", f"entry {self.entry_count_truss}/{self.cfg['maximum_entries_per_truss']}: {reason}")

    def begin_exhausted_reset(self, reason):
        """Reset the gripper before asking the supervisor to home and resume."""
        self.begin_terminal_reset(
            reason, "EXHAUSTED", bool(self.cfg.get("no_ripe_auto_reset", True))
        )

    def begin_view_search_return(self, reason):
        """Skip an unobservable truss after safe alternate views are exhausted."""
        if not self.cfg.get("view_search_exhausted_auto_return", True):
            self.change("BLOCKED", reason + "; automatic view-search return disabled")
            return
        control = self.control
        tracker = {} if control is None else control.get("tracker", {})
        if (control is None or control.get("state") != "GRABBING"
                or not control.get("base_stopped")
                or not control.get("navigation_idle")
                or not tracker.get("stopped")):
            self.change("BLOCKED", reason + "; measured stopped state required for automatic return")
            return
        self.begin_terminal_reset(reason, "TRUSS_SKIPPED", True)

    def begin_terminal_reset(self, reason, terminal_phase, automatic_reset):
        """Reset EE, then let the patrol supervisor home axes and resume search."""
        if not automatic_reset:
            self.change("DONE", reason + "; automatic reset disabled")
            return
        if (self.ee is None or self.ee.get("degrees") is None
                or time.monotonic() - self.ee_received > 0.5
                or self.ee.get("fault")):
            self.change("BLOCKED", reason + "; fresh EE feedback required for reset")
            return
        self.reset_terminal_phase = terminal_phase
        self.reset_terminal_reason = reason
        if not self.ee.get("enabled"):
            self.ee_move("enable")
            self.change("EXHAUSTED_ENABLING", reason + "; enable measured EE hold before return")
        else:
            self.ee_move("move", self.cfg["initial_ee_degrees"])
            self.change("EXHAUSTED_RESETTING_EE", reason + "; move EE to initial angles before return")

    def retry_waypoint(self):
        """Build one 10mm X/Z correction, or upward when near the truss centre."""
        tracker = self.control["tracker"]
        q = np.asarray(tracker["joints"], dtype=float)
        y = float(tracker["y_m"])
        z = float(tracker["z_m"])
        pose = self.solver.forward_kinematics(q)
        step = float(self.cfg["grasp_retry_step_m"])
        zcfg = self.robot["z_tracking"]
        zmin = float(zcfg["min_position_m"])
        zmax = float(zcfg["max_position_m"])
        tool = self._tool_centre(q, y, z)
        near = False
        if self.truss_center_world is not None and self.selected_world is not None:
            near = np.linalg.norm(
                np.asarray(self.selected_world) - np.asarray(self.truss_center_world)
            ) <= float(self.cfg["retry_near_truss_m"])
        if near:
            upward = min(step, max(0.0, zmax - z))
            if upward >= 0.001:
                return dict(joints=q.tolist(), z_m=z + upward), "upward"

        if self.truss_center_world is not None:
            # Keep the depth axis/Y stage fixed during a failed-grasp retry.
            # Correct only image-left/right X and height Z toward the truss.
            centre = np.asarray(self.truss_center_world, dtype=float)
            delta = centre[[0, 2]] - tool[[0, 2]]
            length = float(np.linalg.norm(delta))
            if length > 1e-6:
                delta *= min(step, length) / length
                next_z = float(np.clip(z + delta[1], zmin, zmax))
                actual_z_step = next_z - z
                if math.hypot(float(delta[0]), actual_z_step) < 0.001:
                    delta[0] = 0.0
                    next_z = z
                goal = [pose[0] + delta[0], pose[1], pose[2]]
                solution = self.solver.solve_tracking(
                    goal, q
                )
                if solution.success and (abs(delta[0]) > 0.0005 or abs(next_z-z) > 0.0005):
                    return dict(joints=solution.joints.tolist(), z_m=next_z), "toward_truss_xz"

        # A missing/degenerate centre or an IK edge case should not turn a
        # recoverable missed grasp into BLOCKED. Use the remaining safe upward
        # travel as a deterministic fallback.
        upward = min(step, max(0.0, zmax - z))
        if upward >= 0.001:
            return dict(joints=q.tolist(), z_m=z + upward), "upward_fallback"
        return None, "no_reachable_10mm_retry"

    def start_grasp_retreat(self, confirmed, *, reason=None):
        self.grasp_confidence = "bilateral_load" if confirmed else "unconfirmed"
        self.route = [self.pull_waypoint]
        self.index = 0
        self.arm_move(self.route[0])
        twist = self.retreat_motion.get("twist") if self.retreat_motion else None
        self.change(
            "RETREATING",
            reason or (
                "grasp twist complete; reverse entry by one endpoint" if twist and twist["reached"]
                else "twisting during reverse-entry pull" if twist
                else "bilateral load detected; reverse entry by one endpoint" if confirmed
                else "retry budget exhausted; continue retreat with grasp unconfirmed"
            ),
        )

    def start_grasp_twist(self):
        requested = self.cfg["grasp_twist_deg"]
        if requested == 0.0:
            self.start_calyx_bend()
            return
        if not self.arm_done():
            return
        limits = self.ee.get("roll_limits_deg")
        if (not isinstance(limits, list) or len(limits) != 2
                or not np.isfinite(limits).all() or limits[0] >= limits[1]):
            raise ValueError("EE roll limits unavailable for grasp twist")
        start = float(self.ee["degrees"][0])
        target = grasp_roll_target(start, requested, limits)
        bend = self.retreat_motion.get("calyx_bend") or {}
        if ("start_roll_deg" in bend and abs(start - bend["start_roll_deg"]) <= self.ee_arrival_deg
                and limits[0] <= bend["target_roll_deg"] <= limits[1]):
            target = bend["target_roll_deg"]
        if abs(target - start) <= self.ee_arrival_deg:
            self.get_logger().warning("grasp twist skipped: insufficient roll travel")
            self.start_calyx_bend()
            return
        # Refresh the existing grasp lease with only a new roll target.
        # A new token would discard the measured contact/hold angles.
        self.ee_command["degrees"] = [target, *self.ee_command["degrees"][1:]]
        self.retreat_motion["twist"] = dict(
            start_deg=start, target_deg=target, measured_deg=start,
            pull_start_deg=None, reached=False,
        )
        self.change("TWISTING", f"hold fingers and roll from {start:.1f} to {target:.1f} deg")

    def update_grasp_twist(self):
        twist = self.retreat_motion.get("twist") if self.retreat_motion else None
        if twist is None:
            return True
        if (self.ee is None or self.ee.get("degrees") is None
                or not self.ee.get("measurement_valid", True)
                or time.monotonic() - self.ee_received >= 0.5
                or self.ee.get("token") != self.ee_command["token"]):
            raise ValueError("grasp twist requires fresh EE position")
        twist["measured_deg"] = float(self.ee["degrees"][0])
        roll_arrived = abs(twist["measured_deg"] - twist["target_deg"]) <= self.ee_arrival_deg
        reached = roll_arrived and self.ee_done()
        if reached:
            if not twist["reached"]:
                self.get_logger().info(f"Grasp twist roll reached {twist['measured_deg']:.1f} deg")
            twist["reached"] = True
        return reached

    def advance_grasp_twist(self):
        reached = self.update_grasp_twist()
        twist = self.retreat_motion["twist"]
        direction = math.copysign(1.0, twist["target_deg"] - twist["start_deg"])
        progress = direction * (twist["measured_deg"] - twist["start_deg"])
        lead = self.cfg["grasp_twist_before_pull_deg"]
        if (self.retreat_motion.get("calyx_bend") or {}).get("lift_m"):
            lead = None
        if (reached or (lead is not None and progress >= lead)) and self.arm_done():
            self.start_calyx_bend()

    def start_calyx_bend(self):
        bend = self.retreat_motion.get("calyx_bend") or {}
        if bend.get("lift_m"):
            tracker = self.control["tracker"]
            angles = np.asarray(self.ee["degrees"])
            low, high = np.asarray(bend["finger_limits_deg"])
            if (np.max(np.abs(np.asarray(tracker["joints"]) - bend["joints"])) <= 0.01
                    and abs(tracker["y_m"] - bend["start_y_m"]) <= 0.002
                    and abs(tracker["z_m"] - bend["start_z_m"]) <= 0.002
                    and abs(angles[0] - bend["target_roll_deg"]) <= self.ee_arrival_deg
                    and np.all(angles[1:] >= low - self.ee_arrival_deg)
                    and np.all(angles[1:] <= high + self.ee_arrival_deg)):
                self.arm_move(
                    dict(joints=tracker["joints"], z_m=bend["start_z_m"] + bend["lift_m"]),
                    purpose="entry_z",
                )
                self.change("CALYX_BENDING", f"hold XY and grip; lift Z {bend['lift_m'] * 1000:.1f}mm")
                return
            bend["execution"] = "grasp pose differs from precheck"
            self.get_logger().info("calyx bend skipped: " + bend["execution"])
        self.finish_calyx_bend()

    def finish_calyx_bend(self):
        if self.phase == "CALYX_BENDING":
            bend = self.retreat_motion["calyx_bend"]
            z = self.motion["z_m"]
            bend["measured_m"] = z - bend["start_z_m"]
            bend["execution"] = "completed"
            self.pull_waypoint["z_m"] = self.q1_waypoint["z_m"] = z
            self.get_logger().info(f"Calyx bend complete: measured lift {bend['measured_m'] * 1000:.1f}mm")
            self.update_grasp_twist()
        twist = self.retreat_motion.get("twist")
        if twist is not None:
            twist["pull_start_deg"] = twist["measured_deg"]
        self.start_grasp_retreat(True)

    def begin_grasp_retry(self):
        waypoint, direction = self.retry_waypoint()
        if waypoint is None:
            self.grasp_retries = int(self.cfg["grasp_no_contact_retries"])
            self.get_logger().warning("grasp retry skipped: " + direction)
            self.start_grasp_retreat(False)
            return
        self.grasp_retries += 1
        self.grasp_retry_waypoint = waypoint
        self.ee_move("move", self.plan["degrees"])
        currents = self.ee.get("current_ma")
        self.change(
            "GRASP_RETRY_OPENING",
            "no bilateral load current_ma=%s; open then move 10mm %s, retry %d/%d"
            % (currents, direction, self.grasp_retries,
               self.cfg["grasp_no_contact_retries"]),
        )

    def reobserve_grasp_retry(self, now):
        radius = (self.fruit_reference or {}).get("sphere_radius_m")
        if radius is None:
            radius = self.plan["diameter_m"] / 2.0
        if (self.frame is not None and self.frame.metadata.get("registered_pose")
                and self.frame.stamp > self.retry_open_stamp
                and self.recent_target_visible(self.selected_world, now, surface_radius=radius)):
            self.arm_move(self.grasp_retry_waypoint, purpose="grasp_retry")
            self.change("GRASP_RETRY_CORRECTING", "same fruit confirmed; apply bounded X/Z correction")
        elif now - self.started >= 1.0:
            self.get_logger().info("Grasp retries ended: the selected fruit was not confirmed after reopening")
            self.start_grasp_retreat(False, reason="fruit unconfirmed after reopening; retract before reselection")

    def reobserve(self, reason, *, shape_retry=False, preferred_world=None):
        angles = [angle for angle in self.cfg["reobserve_angles_deg"]
                  if angle not in self.view_angles_tried]
        limit = max(self.cfg["maximum_reobservations"], int(shape_retry))
        if (not angles or len(self.view_angles_tried) >= limit
                or self.control is None):
            self.begin_view_search_return(
                "no feasible entry after %d alternate views; %s"
                % (len(self.view_angles_tried), reason)
            )
            return
        tracker = self.control["tracker"]
        centre = self.truss_center_world or self.selected_world
        if centre is None:
            self.begin_view_search_return(
                "no registered truss centre for alternate-view search; " + reason
            )
            return
        if (self.ee is None or self.ee.get("degrees") is None
                or time.monotonic() - self.ee_received > 0.5):
            self.begin_view_search_return(reason + "; fresh EE pose required to check alternate view")
            return
        self.get_logger().info(
            ("ripe fruit geometry rejected; change view before deciding entry: " if shape_retry
             else "near-harvest reobservation requested: ") + reason
        )
        self.observation_tracker = tracker
        if preferred_world is None:
            previous = [anchor for anchors in self.deferred_fruits_by_view.values() for anchor in anchors]
            preferred_world = previous[-1] if previous else None
        args = ("orbit", self.planning_frame(), tracker["joints"], tracker["y_m"],
                tracker["z_m"], centre, self.front_camera, angles, self.ee["degrees"], None)
        side = GrabHarvest.view_side_reference(self, preferred_world)
        self.sweep_job = self.submit(*args) if side is None else self.submit(*args, False, False, side)
        self.sweep_token = self.session_token
        self.change("VIEW_PLANNING", "compare reachable views " + str(angles) + "deg")

    def view_side_reference(self, point):
        origin = self.truss_side_origin_world
        if point is None or origin is None:
            return None
        return dict(point=point, origin=origin, front_pose=self.truss_arrival_pose)

    def front_log(self, event, **details):
        self.get_logger().info("FRONT_TRUSS=" + json.dumps(
            _json_native(dict(event=event, cycle=self.control["cycle"],
                              target_id=self.control.get("target_id"), **details)),
            allow_nan=False, separators=(",", ":"),
        ))

    def collect_front_frame(self, frame, registered):
        if not self.cfg["front_truss"]["enabled"]:
            return
        patrol = frame.metadata.get("patrol") or {}
        cycle = (patrol.get("session"), patrol.get("cycle"))
        if (cycle != self.front_collection
                or self.front_decided and self.session_token and cycle == self.session_token[:2]):
            return
        self.front_total = max(self.front_total, patrol.get("approach_frames", 0))
        if patrol.get("mode") != "APPROACH" or frame.stamp <= self.front_last_stamp:
            return
        self.front_last_stamp = frame.stamp
        if registered is None:
            self.front_frames.append(frame)
        else:
            self.keep_front_sample(registered)

    def keep_front_sample(self, frame):
        if not frame.metadata.get("registered_pose"):
            return
        sample = front_truss.approach_sample(
            frame, self.control.get("target_id"), self.cfg["front_truss"],
        )
        if sample is not None:
            self.front_history.append(sample)

    def drain_front_frames(self, stamp):
        # TF at the exposure may need the next arm feedback sample. Keep a
        # short queue, and still count expired frames in the denominator.
        for _ in range(min(2, len(self.front_frames))):
            frame = self.front_frames[0]
            if stamp - frame.stamp > self.cfg["maximum_observation_age_sec"]:
                self.front_frames.popleft()
                continue
            registered = self.register(frame)
            if registered is None:
                break
            self.front_frames.popleft()
            self.keep_front_sample(registered)

    def front_side(self):
        return "left" if self.front_step < 2 else "right"

    def submit_observation(self):
        control = self.control.copy()
        frame = self.planning_frame()
        if not self.front_decided:
            self.observation_op = "front_assess"
            history = self.front_history if self.front_collection == self.session_token[:2] else []
            total = self.front_total if self.front_collection == self.session_token[:2] else 0
            return self.submit("front_assess", frame, control.get("target_id"), list(history), total)
        if self.front_return_needed:
            self.observation_op = "front_return"
            if self.ee is None or self.ee.get("degrees") is None or time.monotonic() - self.ee_received > 0.5:
                raise ValueError("fresh EE pose required to check reverse view path")
            return self.submit("front_return", frame, control["tracker"], self.front_outbound,
                               self.front_outbound["centre"], self.ee["degrees"])
        # A frontal view identifies the truss. Try a short, clear entry from
        # the current posture before spending time on a side observation.
        if self.front_direct_pending and self.front_reference is not None and self.replan_target_world is None:
            self.observation_op = "front_direct"
            return self.submit(
                "analyse", frame, control, self.front_reference["members"], self.excluded,
                None, self.deferred_fruits, True, False, True,
            )
        if (self.replan_target_world is not None and not self.alternative_probe_used
                and (self.entry_replans == 1 or self.entry_retry_view_pending)):
            self.observation_op = "alternate_fruit"
            side_view = self.front_outbound is not None or self.front_camera is not None
            centres = self.truss_centres or [self.replan_target_world]
            return self.submit(
                "analyse", frame, control, centres, self.excluded,
                None, self.deferred_fruits, True, side_view, True, self.replan_target_world,
            )
        if self.front_reference is not None and self.front_step < len(self.front_angles):
            self.observation_op = "front_scene"
            angle = None if self.front_outbound is None else self.front_outbound["angle"]
            return self.submit("front_scene", frame, control, self.front_reference,
                               self.front_side(), angle, self.excluded, self.deferred_fruits,
                               self.replan_target_world)
        if self.front_reference is not None:
            self.front_log("ordinary_selection", reason="both_sides_exhausted",
                           entries_used=self.entry_count_truss)
        self.front_reference = None
        if self.entry_retry_view_pending:
            self.entry_retry_view_pending = False
            ee = (self.ee or {}).get("degrees")
            if ee is not None and time.monotonic() - self.ee_received <= 0.5:
                tracker = control["tracker"]
                self.observation_op = "entry_retry_view"
                anchor = self.replan_target_world
                self.side_retry_anchors.append(list(anchor))
                self.get_logger().info("Compare side views before retrying the same fruit")
                angles = [a for a in self.cfg["entry_retry_view_angles_deg"]
                          if a not in self.view_angles_tried]
                args = ("orbit", frame, tracker["joints"], tracker["y_m"], tracker["z_m"],
                        anchor, self.front_camera, angles, ee, self.fruit_reference, False, True)
                side = GrabHarvest.view_side_reference(self, anchor)
                return self.submit(*args) if side is None else self.submit(*args, side)
        self.observation_op = "analyse"
        side_view = self.front_camera is not None and self.cfg.get("side_view_on_entry_retry", False)
        centres = self.truss_centres
        if side_view and not centres and self.selected_world is not None:
            centres = [self.selected_world]
        return self.submit("analyse", frame, control, centres, self.excluded,
                           self.replan_target_world, self.deferred_fruits, self.prefer_front,
                           side_view)

    def advance_front_candidate(self, reason, *, detail=None, skip_side=False):
        side, angle = self.front_side(), self.front_angles[self.front_step]
        self.front_step = (2 if side == "left" else len(self.front_angles)) if skip_side else self.front_step + 1
        next_angle = self.front_angles[self.front_step] if self.front_step < len(self.front_angles) else None
        self.front_log("candidate_rejected", side=side, angle_deg=angle, reason=reason, detail=detail,
                       next_angle_deg=next_angle, return_to_front=self.front_outbound is not None)
        self.front_return_needed = self.front_outbound is not None
        self.change("SETTLE", "return via checked reverse path" if self.front_return_needed
                    else "reobserve front before next view or ordinary selection")

    def consume_observation(self, result):
        if self.observation_op == "analyse":
            self.observe_result(result, self.observation_capture_stamp)
        elif self.observation_op == "entry_retry_view":
            if "route" in result:
                self.follow_observation_view(result)
            else:
                self.get_logger().info("No useful side route: " + result["reason"])
                self.defer_current_fruit(result["reason"])
                self.change("SETTLE", "side view unavailable; look for another ripe fruit")
        elif self.observation_op == "front_assess":
            self.front_decided = True
            self.front_history.clear()
            self.front_frames.clear()
            self.front_reference = result.get("front")
            self.front_direct_pending = self.front_reference is not None
            self.front_log("front_assessment", reason=result["reason"], **result["diagnostics"])
        elif self.observation_op in ("front_direct", "alternate_fruit"):
            frontal = self.observation_op == "front_direct"
            if frontal:
                self.front_direct_pending = False
            else:
                self.alternative_probe_used = True
            plan = result.get("plan") or {}
            if plan and (frontal or plan.get("easy_entry")):
                if not frontal:
                    self.replan_target_world = None
                    self.entry_replans = 0
                    self.entry_retry_view_pending = False
                self.front_log(self.observation_op, result="accepted",
                               detection_index=result["fruit_index"],
                               clearance_m=plan["minimum_clearance_m"],
                               travel_m=plan["entry_travel_m"])
                self.observe_result(result, self.observation_capture_stamp)
            else:
                self.front_log(self.observation_op, result="continue_search",
                               reason=result.get("reason", "entry margin or visibility insufficient"))
        elif self.observation_op == "front_return":
            self.arm_follow_path(self.observation_tracker["joints"], result["route"], "view", view=result)
            self.front_log("return_to_front", result="reverse_path_accepted")
            self.change("VIEW_MOVING", "return via certified reverse view path")
        else:
            self.consume_front_scene(result)

    def follow_observation_view(self, result):
        self.route, self.front_camera = result["route"], result["front"]
        angle = result["angle_deg"]
        self.view_angles_tried.add(angle)
        self.search_view_goal_deg = angle
        self.index = 0
        self.arm_follow_path(self.observation_tracker["joints"], self.route, "view", view=result)
        rail = ("" if "y_m" not in result else
                f"; Y={result['y_m'] * 1000:.1f}mm ({result['view_y_order']})")
        self.change("VIEW_MOVING", f"certified observation sweep {angle:+g}deg{rail}")

    def consume_front_scene(self, result):
        if result.get("truss_center_world") is not None:
            self.truss_center_world = result["truss_center_world"]
        self.truss_centres = result["truss_centres"]
        angle = self.front_angles[self.front_step]
        side = self.front_side()
        if "plan" in result:
            self.front_log("entry_candidate", side=side, angle_deg=angle, result="accepted",
                           detection_index=result["fruit_index"],
                           entry_yaw_deg=math.degrees(result["plan"]["entry_yaw_rad"]))
            self.observe_result(result, self.observation_capture_stamp)
        elif self.front_outbound is not None:
            if self.replan_target_world is not None:
                self.defer_current_fruit(result["reason"])
                self.change("SETTLE", "same-side reobservation after entry retry")
            else:
                self.advance_front_candidate(result["reason"], detail=result.get("detail"))
        elif result.get("truss_center_world") is None:
            self.front_log("ordinary_selection", reason="same_truss_unconfirmed")
            self.front_reference = None
        elif result["reason"] in ("no_ripe_on_side", "no_entry_path"):
            self.advance_front_candidate(result["reason"], skip_side=True)
        else:
            if self.ee is None or self.ee.get("degrees") is None or time.monotonic() - self.ee_received > 0.5:
                raise ValueError("fresh EE pose required for front view")
            tracker = self.observation_tracker
            self.front_log("view_candidate", side=side, angle_deg=angle, reason=result["reason"],
                           visibility=result["front_visibility"])
            self.sweep_job = self.submit(
                "orbit", self.planning_frame(), tracker["joints"], tracker["y_m"],
                tracker["z_m"], self.truss_center_world, self.front_reference["camera"],
                [angle], self.ee["degrees"], None, True,
            )
            self.sweep_token = self.session_token
            self.change("FRONT_VIEW_PLANNING", f"check {side} view at {angle:+g}deg")

    def planning_frame(self):
        ee_degrees = [180.0, 180.0, 180.0]
        if self.ee is not None and self.ee.get("degrees") is not None:
            ee_degrees = list(self.ee["degrees"])
        return replace(self.frame, metadata={
            **self.frame.metadata, **self.plan_metadata, "ee_degrees": ee_degrees,
        })

    def recent_target_visible(self, centre, now, *, surface_radius=None):
        if (self.frame is None
                or now - self.last_processed > self.cfg["maximum_observation_age_sec"]):
            return False
        local = (np.asarray(centre) - self.frame.t_map_camera[:3, 3]) @ self.frame.t_map_camera[:3, :3]
        if local[2] <= 0.02:
            return False
        uv = self.frame.intr.project(local)
        if not np.isfinite(uv).all():
            return False
        u, v = (int(round(value)) for value in uv)
        depth_gate = float(self.cfg["target_visibility_depth_gate_m"])
        expected_depth = local[2]
        if surface_radius is not None:
            expected_depth -= surface_radius
            depth_gate = 0.012
        matches = 0
        for detection in self.frame.detections:
            if str(detection.get("class_name", "")).lower() != "tomato":
                continue
            mask = detection.get("mask")
            if mask is None or not (0 <= v < mask.shape[0] and 0 <= u < mask.shape[1]):
                continue
            x0, y0 = max(0, u - 8), max(0, v - 8)
            ys, xs = np.nonzero(mask[y0:v+9, x0:u+9])
            support = (xs + x0 - u)**2 + (ys + y0 - v)**2 <= 64
            if not np.any(support):
                continue
            if self.frame.depth is not None:
                depth = self.frame.depth[ys[support] + y0, xs[support] + x0]
                valid = np.isfinite(depth) & (depth > 0.06) & (depth < 0.6)
                if valid.sum() < 8 or abs(float(np.median(depth[valid])) - expected_depth) > depth_gate:
                    continue
            elif surface_radius is not None:
                continue
            if surface_radius is None:
                return True
            matches += 1
        return matches == 1

    def receive_entry_matches(self, now, recheck):
        # The single worker sends only the small identity result before doing
        # obstacle/IK work. A cancelled future can still send its last event.
        while self.match_receiver.poll():
            kind, scene, token, capture, centre = self.match_receiver.recv()
            if (self.entry_job is None or scene != self.scene
                    or token != self.arm_command["token"] or capture != self.last_adapt_stamp):
                continue
            age = self.get_clock().now().nanoseconds / 1e9 - capture
            fresh = -0.05 <= age <= self.cfg["maximum_observation_age_sec"]
            delta = np.asarray(centre) - self.plan["centre_world"]
            stable = (np.linalg.norm(delta[:2]) < self.cfg["entry_replan_shift_m"]
                      and abs(delta[2]) <= self.cfg["entry_replan_z_tolerance_m"])
            if kind == "invalidated":
                self.entry_route_blocked = True
                continue
            if kind == "clear":
                if (fresh and not recheck
                        and self.index <= self.entry_job_origin["checked_through"]):
                    self.entry_last_checked_at = now - max(0.0, age)
                continue
            self._entry_match_event = dict(capture_stamp=capture, age_ms=age * 1000,
                                          fresh=fresh, stable=bool(stable), token=token)
            if not fresh or recheck:
                continue
            # Identity is usable before the path result. Only an explicit
            # invalidation can reject a checked route, not one noisy fit.
            self.entry_last_seen_at = now - max(0.0, age)

    def advance_entry(self, now):
        tracker = self.control["tracker"]
        parallel_stage = self.arm_command["purpose"] == "entry_staging"
        z_stage = self.arm_command["purpose"] == "entry_z" or parallel_stage
        grasp_z_correcting = z_stage and self.entry_z_before_grasp_correction is not None
        pausing = self.arm_command.get("pause", False)
        progress = self.path_progress()
        if progress is not None:
            self.index = self.entry_path_offset + progress
        late_entry = (progress is not None
                      and self.entry_path_offset + (self.motion.get("measured_waypoint_index") or 0)
                      >= self.cfg["entry_continue_after_segment"])
        done = self.arm_done() and (not pausing or self.motion["phase"] == "XY_PAUSED")
        if ((z_stage or pausing) and not done) or (parallel_stage and not self.ee_done()):
            return
        recheck = z_stage or pausing
        if self.entry_using_saved_route and not recheck:
            if done and self.ee_done():
                self.finish_entry()
            return
        if not self.entry_pending and (recheck or done):
            self.entry_pending = True
            self.entry_wait_started = now
            self.entry_stop_stamp = float(self.motion["stamp"])
            self.entry_no_match_since = None
            if z_stage:
                if parallel_stage:
                    self.entry_stop_stamp = max(
                        self.entry_stop_stamp, self.ee.get("measurement_stamp") or self.ee["stamp"],
                    )
                self.get_logger().info(
                    "Grasp Z correction stopped; wait for a newer RGB-D frame to confirm grasp pose"
                    if grasp_z_correcting else
                    "Staging stopped; wait for a newer RGB-D frame to check XY entry"
                )
            elif pausing and (progress or self.motion["waypoint_fraction"] > 1e-5):
                self.entry_legs.append((self.arm_command["joint_path"],
                                        [progress, self.motion["waypoint_fraction"]],
                                        self.arm_command["z_m"]))

        if pausing and getattr(self, "entry_grasp_after_pause", None) and self.accept_grasp_after_pause(tracker):
            return

        if self.entry_job is not None:
            self.receive_entry_matches(now, recheck)
        if self.entry_job is not None and self.entry_job.done():
            result = self.worker_result(self.entry_job)
            origin = self.entry_job_origin
            self.entry_job = None
            self.entry_job_origin = None
            observation = self._entry_association_event
            if pausing and origin["token"] == self.arm_command["token"] and observation:
                capture = observation["capture_stamp"]
                if capture > self.entry_stop_stamp:
                    if result is None:
                        if self.entry_no_match_since is None:
                            self.entry_no_match_since = capture
                        elif capture - self.entry_no_match_since >= self.cfg["entry_confirmed_loss_sec"]:
                            self.begin_entry_replan_return(
                                self.selected_world, "same fruit could not be confirmed after XY stop",
                            )
                            return
                    else:
                        self.entry_no_match_since = None
            same_job = result is not None and origin["token"] == self.arm_command["token"]
            current = same_job and self.entry_observation_current(result, now)
            if same_job and recheck and result.get("path_error"):
                self.entry_status = result["path_error"]
            if (current and not recheck
                    and result["path_status"] == "unmasked_surface_requires_stopped_recheck"):
                self.entry_status = "locked fruit surface visible; check short final adjustment"
                self.pause_entry()
                return
            if same_job and not recheck and (
                    result["opening_error"] or result["route"] is not None or
                    result["path_status"] in ("no_replanned_path", "fruit_height_changed")):
                if current:
                    self.selected_world = result["centre"]
                    self.fruit_reference = result["fruit_reference"]
                    self.selected = self.fruit_reference["detection_index"]
                self.entry_route_blocked = True
                self.entry_status = result.get("path_error") or result["opening_error"] or result["path_status"]
                self.pause_entry()
                if current and result.get("grasp_after_pause"):
                    self.entry_grasp_after_pause = result["fruit_reference"]
                return
            if (same_job and recheck and not current and result.get("route")
                    and result["path_status"] == "updated"):
                # The next exposure must certify this proposal before any motion.
                self.entry_candidate = (origin, result)
            if current:
                self.selected_world = result["centre"]
                self.fruit_reference = result["fruit_reference"]
                self.selected = self.fruit_reference["detection_index"]
                self.entry_status = result.get("path_error") or result["opening_error"] or result["path_status"]
                if result.get("stopped_grasp") and self.accept_stopped_entry_grasp(result, origin, tracker):
                    return
                if recheck:
                    if not grasp_z_correcting and self.accept_staged_entry(result, origin, tracker, now):
                        return
                elif result["path_status"] == "unchanged":
                    self.entry_route_blocked = False
                    capture = result["fruit_reference"]["capture_stamp"]
                    age = self.get_clock().now().nanoseconds / 1e9 - capture
                    self.entry_last_seen_at = now - max(0.0, age)
                    if self.index <= origin.get("checked_through", self.index):
                        self.entry_last_checked_at = self.entry_last_seen_at
                    self.parallel_entry_opening(result)
                    if (done and capture > self.entry_stop_stamp and self.ee_done()
                            and result["gap_m"] <= self.plan["gap_m"] + 0.0005):
                        self.finish_entry()
                        return
                elif result["path_status"] != "fruit_shift_unconfirmed":
                    self.entry_route_blocked = True

        # While the approved path runs, keep checking the target and updating
        # the fingers. Brake only if tracking or the approved path is lost.
        if (not recheck and self.entry_last_checked_at is not None
                and now - self.entry_last_checked_at >= self.cfg.get(
                    "entry_sweep_max_age_sec", self.cfg["maximum_observation_age_sec"])
                and self.entry_last_seen_at is not None
                and now - self.entry_last_seen_at < self.cfg["maximum_observation_age_sec"]):
            self.entry_status = "next XY segment validation overdue"
            self.entry_route_blocked = True
            self.pause_entry()
            return

        if not recheck and self.entry_last_seen_at is not None and (
                now - self.entry_last_seen_at >= self.cfg["maximum_observation_age_sec"]):
            clearance = self.plan.get("minimum_clearance_m")
            crowded_path = (self.cfg.get("entry_check_finger_shafts") and clearance is not None
                            and clearance < self.cfg["fruit_selection"]["fast_clearance_m"])
            if late_entry and not self.entry_route_blocked and not crowded_path and self.ee_done():
                self.clear_entry_preview()
                self.entry_using_saved_route = True
                self.get_logger().warning(
                    f"fruit lost after {self.index} XY segments; finish on the approved path"
                )
                if done:
                    self.finish_entry()
                return
            self.entry_status = ("fruit lost on a close approach to another object" if crowded_path
                                 else "no fresh unambiguous fruit observation")
            self.pause_entry()
            return

        if (self.entry_job is None and self.frame is not None
                and tracker.get("joints") is not None
                and tracker.get("y_m") is not None and tracker.get("z_m") is not None
                and (not grasp_z_correcting or (self.ee_done() and tracker.get("stopped")))
                and now - self.last_processed <= self.cfg["maximum_observation_age_sec"]
                and self.frame.stamp != self.last_adapt_stamp
                and (not recheck or self.frame.stamp > self.entry_stop_stamp)):
            segment = dict(
                measured_joints=list(tracker["joints"]), next_waypoint=None,
                opening_in_progress=not self.ee_done(), resume=pausing,
            )
            if (self.entry_z_verified and self.ee_done() and tracker.get("stopped")
                    and self.cfg.get("entry_grasp_after_pause_max_age_sec", 0.0)):
                if grasp_z_correcting:
                    segment["stopped_grasp"] = "after_lift"
                elif pausing or (done and late_entry):
                    segment["stopped_grasp"] = "check"
                if segment.get("stopped_grasp") and late_entry:
                    segment["allow_unmasked"] = True
            origin = dict(token=self.arm_command["token"], joints=list(tracker["joints"]),
                          y_m=tracker["y_m"], z_m=tracker["z_m"])
            if segment.get("stopped_grasp"):
                origin["stopped_joints"] = segment["measured_joints"]
            if recheck and self.entry_candidate is not None:
                old_origin, candidate = self.entry_candidate
                self.entry_candidate = None
                age = self.get_clock().now().nanoseconds / 1e9 - candidate["fruit_reference"]["capture_stamp"]
                if (old_origin["token"] == origin["token"]
                        and 0 <= age <= self.cfg.get("entry_result_valid_sec", 15.0)
                        and self.entry_start_matches(old_origin, tracker)):
                    segment["candidate"] = candidate
                    # Preserve the checked joint interpolation, but use the
                    # latest measured Y/Z for every new collision query.
                    origin["joints"] = old_origin["joints"]
                    segment["candidate_stage_y_m"] = old_origin["y_m"]
            if not recheck and self.index < len(self.route):
                index = self.index - self.entry_path_offset
                origin["joints"] = self.route[self.index]["joints"]
                origin["checked_through"] = min(self.index + 1, len(self.route) - 1)
                segment["current_samples"] = self.entry_samples[index]
                segment["remaining_samples"] = [
                    sample for part in self.entry_samples[index:] for sample in part
                ]
                if self.index + 1 < len(self.route):
                    segment["next_waypoint"] = self.route[self.index + 1]
                    segment["next_samples"] = self.entry_samples[index + 1]
                if self.index >= len(self.route) - 3:
                    segment["grasp_endpoints"] = self.route[-1:]
            self.last_adapt_stamp = self.frame.stamp
            self.entry_job_origin = origin
            self.entry_job = self.submit(
                "entry", self.planning_frame(),
                {key: value for key, value in self.plan.items() if key != "waypoints"},
                self.selected_world,
                origin, self.ee["degrees"], self.fruit_reference, recheck, segment,
            )

        if (self.entry_pending and now - self.entry_wait_started
                > self.cfg.get("entry_reobserve_timeout_sec", 3.0)):
            status = self.entry_status or "no fresh unambiguous fruit observation"
            self.begin_entry_replan_return(self.selected_world, status)

    def pause_entry(self):
        self.get_logger().info(f"Braking XY entry: {self.entry_status}")
        self.arm_command = dict(self.arm_command, pause=True)
        self.entry_pending = False
        self.clear_entry_preview()

    def accept_grasp_after_pause(self, tracker):
        reference = getattr(self, "entry_grasp_after_pause", None)
        maximum_age = self.cfg.get("entry_grasp_after_pause_max_age_sec", 0.0)
        if (not reference or not maximum_age or not self.entry_z_verified
                or not self.ee_done() or not tracker.get("stopped")):
            return False
        stamp = self.get_clock().now().nanoseconds / 1e9
        measurement = tracker.get("measurement_stamp")
        if (measurement is None or not -0.05 <= stamp - measurement <= 0.5
                or not 0 <= stamp - reference["capture_stamp"] <= maximum_age):
            return False
        tool = tool_pose(self.solver, tracker["joints"], tracker["y_m"], tracker["z_m"],
                         self.robot["target"], self.cfg)
        max_forward_error = self.cfg.get("entry_grasp_max_forward_error_m")
        if not self.geometry.can_grasp_at_pose(
                tool, self.ee["degrees"], reference["centre_world"], reference["diameter_m"],
                max_forward_error_m=max_forward_error):
            return False
        self.selected_world, self.fruit_reference = reference["centre_world"], reference
        self.entry_recovery_closing = max_forward_error is not None
        self.entry_using_saved_route = True
        self.get_logger().info("Fruit within measured closing geometry after replan brake")
        self.finish_entry(grasp_confirmed=True)
        return True

    def accept_stopped_entry_grasp(self, result, origin, tracker):
        reference = result["fruit_reference"]
        if (reference["capture_stamp"] <= self.entry_stop_stamp
                or not tracker.get("stopped") or not self.ee_done()
                or not self.entry_start_matches(dict(origin, joints=origin["stopped_joints"]), tracker)):
            return False
        lift = result["stopped_grasp"]["lift_m"]
        if lift > 0:
            if self.entry_z_before_grasp_correction is not None:
                return False
            # Use the worker's checked Z endpoint. Preserve the original height
            # so a failed recheck can use the already traveled XY path home.
            self.entry_z_before_grasp_correction = origin["z_m"]
            self.clear_entry_preview()
            self.entry_pending = False
            self.arm_move(dict(joints=list(tracker["joints"]), z_m=origin["z_m"] + lift),
                          purpose="entry_z")
            self.reason = f"stopped entry: lift Z {lift * 1000:.1f}mm before rechecking grasp"
            self.get_logger().info(self.reason)
            return True
        tool = tool_pose(self.solver, tracker["joints"], tracker["y_m"], tracker["z_m"],
                         self.robot["target"], self.cfg)
        if not self.geometry.can_grasp_at_pose(
                tool, self.ee["degrees"], reference["centre_world"], reference["diameter_m"],
                sphere_radius=reference.get("sphere_radius_m"),
                max_forward_error_m=self.cfg.get("entry_grasp_max_forward_error_m")):
            return False
        self.entry_recovery_closing = True
        self.get_logger().info("Fruit confirmed in measured grasp range at XY stop")
        self.finish_entry(grasp_confirmed=True)
        return True

    def accept_staged_entry(self, result, origin, tracker, now):
        if result["opening_error"] or result["route"] is None or result["path_status"] != "updated":
            return False
        if not self.entry_start_matches(origin, tracker):
            self.entry_status = "replan start differs from measured pose"
            return False
        # Check the plan again after any change in the roll or finger opening.
        if not self.ee_done():
            return False
        if not np.allclose(result["degrees"], self.ee["degrees"], atol=self.ee_arrival_deg, rtol=0):
            self.plan.update(degrees=result["degrees"], gap_m=result["gap_m"],
                             diameter_m=result["diameter_m"])
            self.ee_move("move", result["degrees"])
            self.change("ENTRY_OPENING", "adjust opening and roll at stopped XY")
            return True
        self.route[self.index:] = result["route"]
        self.plan.update(waypoints=self.route, centre_world=result.get("route_centre", result["centre"]),
                         degrees=result["degrees"], gap_m=result["gap_m"],
                         diameter_m=result["diameter_m"])
        clearance = [value for value in (self.plan.get("minimum_clearance_m"),
                                         result.get("minimum_clearance_m")) if value is not None]
        if clearance:
            self.plan["minimum_clearance_m"] = min(clearance)
        self.entry_z_verified = True
        self.entry_pending = False
        age = self.get_clock().now().nanoseconds / 1e9 - result["fruit_reference"]["capture_stamp"]
        self.entry_last_seen_at = now - max(0.0, age)
        self.entry_last_checked_at = self.entry_last_seen_at
        self.entry_route_blocked = False
        self.entry_path_offset = self.index
        curve = self.arm_follow_path(origin["joints"], self.route[self.index:], "entry_xy")
        self.entry_samples = [curve.segment_samples(i) for i in range(len(curve.intervals))]
        self.reason = f"continuous XY entry: {len(self.route) - self.index} waypoints at measured Z"
        if result["fruit_reference"].get("unmasked_surface"):
            self.entry_using_saved_route = True
            self.entry_recovery_closing = True
            self.entry_final_adjustment = True
            self.get_logger().info("Short final adjustment certified using the locked red RGB-D surface")
        self.get_logger().info(self.reason)
        return True

    def entry_start_matches(self, origin, tracker):
        planned_start = np.asarray(origin["joints"])
        stamp = tracker.get("measurement_stamp")
        q = np.asarray(tracker["joints"], dtype=float)
        return not (q.shape != (3,) or not np.isfinite(q).all()
                or tracker.get("y_m") is None or tracker.get("z_m") is None
                or not np.isfinite([tracker["y_m"], tracker["z_m"]]).all()
                or stamp is None
                or not -0.05 <= self.get_clock().now().nanoseconds / 1e9 - stamp <= 0.5
                or np.max(np.abs(q - planned_start)) > math.radians(1.0)
                or np.linalg.norm(self.solver.forward_kinematics(q)[:2]
                                  - self.solver.forward_kinematics(planned_start)[:2]) > 0.003
                or abs(tracker["y_m"] - origin["y_m"]) > 0.002
                or abs(tracker["z_m"] - origin["z_m"]) > 0.002)

    def entry_observation_current(self, result, now):
        stamp = self.get_clock().now().nanoseconds / 1e9
        age = stamp - result["fruit_reference"]["capture_stamp"]
        maximum_age = min(self.cfg.get("entry_result_valid_sec", 15.0),
                          self.cfg["maximum_observation_age_sec"])
        return (-0.05 <= age <= maximum_age and self.frame is not None
                and (self.frame.stamp == result["fruit_reference"]["capture_stamp"]
                     or (result["fruit_reference"].get("partial_surface")
                         and self.frame.metadata.get("registered_pose")
                         and now - self.last_processed <= self.cfg["maximum_observation_age_sec"])
                     or self.recent_target_visible(result["centre"], now)))

    def reset_entry_visibility(self):
        self.entry_last_seen_at = None
        self.entry_last_checked_at = None
        self.entry_candidate = None
        self.entry_route_blocked = False
        self.entry_using_saved_route = False
        self.entry_final_adjustment = False

    def parallel_entry_opening(self, result):
        if (result["opening_error"] is not None
                or abs(result["degrees"][0] - self.plan["degrees"][0]) > 0.1):
            return
        # Do not replace an in-flight finger target and restart the servo
        # settling timer. New observations continue to refine the diameter.
        self.plan["diameter_m"] = max(self.plan["diameter_m"], result["diameter_m"])
        if result["gap_m"] <= self.plan["gap_m"] + 0.0005 or not self.ee_done():
            return
        self.ee_move("move", result["degrees"])
        self.plan.update(degrees=result["degrees"], gap_m=result["gap_m"])
        self.get_logger().info(
            f"Parallel finger opening to {result['gap_m'] * 1000:.1f} mm "
            f"(measured fruit diameter {result['measured_diameter_mm']:.1f} mm)"
        )

    def clear_entry_preview(self):
        self.entry_candidate = None
        self.entry_grasp_after_pause = None
        if self.entry_job is not None:
            self.entry_job.cancel()
        self.entry_job = None
        self.entry_job_origin = None
        self.entry_status = None

    def set_search_view(self, angle):
        self.search_view_deg = float(angle)
        self.deferred_fruits = self.deferred_fruits_by_view.setdefault(self.search_view_deg, [])

    def defer_current_fruit(self, reason):
        centre = self.fruit_selection_world or self.replan_target_world or self.selected_world
        self.deferred_fruits.append(list(centre))
        self.prefer_front = True
        self.replan_target_world = None
        self.entry_replans = 0
        self.entry_retry_view_pending = False
        if not self.cfg.get("side_view_on_entry_retry", False):
            self.view_angles_tried.clear()
            self.front_camera = None
        self.get_logger().info(
            f"Fruit deferred at {centre} from view {self.search_view_deg:+g}deg; "
            f"try another ripe fruit. {reason}"
        )

    def finish_entry_replan_return(self):
        self.arm_command = None
        self.route = []
        self.index = 0
        self.entry_start = None
        self.plan = None
        self.entry_pending = False
        self.clear_entry_preview()
        self.last_adapt_stamp = None
        self.new_scene()
        if self.entry_retry_view_pending:
            self.change("SETTLE", "returned to entry start; evaluate side views for this fruit")
        elif ("stem_in_grasp" in self.reason
                or self.entry_replans >= self.cfg["maximum_entry_replans"]):
            self.defer_current_fruit(self.reason.partition("; retracing")[0])
            self.change("SETTLE", "returned to entry start; look for another ripe fruit")
        else:
            self.entry_replans += 1
            self.change("SETTLE", "at entry start; reobserve and replan the same fruit")

    def can_retry_from_side(self, anchor):
        if (anchor is None or not self.cfg.get("side_view_on_entry_retry", False)
                or self.front_reference is not None
                or len(self.view_angles_tried) >= self.cfg["maximum_reobservations"]
                or all(a in self.view_angles_tried for a in self.cfg["entry_retry_view_angles_deg"])
                or not (self.sim or self.cfg["calibration_valid"])):
            return False
        gate = self.cfg["deferred_fruit_gate_m"]
        return all(np.linalg.norm(np.subtract(anchor, tried)) > gate for tried in self.side_retry_anchors)

    def begin_entry_replan_return(self, centre_world, reason):
        """Retrace only the joint curves already traveled before observing again."""
        centre = np.asarray(centre_world, dtype=float)
        if centre.shape != (3,) or not np.isfinite(centre).all():
            raise ValueError("shifted fruit has no valid centre for replan")
        self.selected_world = centre.tolist()
        self.replan_target_world = self.fruit_selection_world or centre.tolist()
        self.entry_retry_view_pending = self.can_retry_from_side(self.replan_target_world)

        if self.entry_start is None:
            raise ValueError("entry route history unavailable for recovery")
        self.index = 0
        self.entry_pending = False
        self.clear_entry_preview()
        self.last_adapt_stamp = None
        self.retrace_home_sent = False
        self.next_retrace_leg()
        self.change(
            "ENTRY_REPLAN_RETURN",
            reason + "; retracing to entry start before replan",
        )

    def next_retrace_leg(self):
        if self.entry_z_before_grasp_correction is not None:
            original_z = self.entry_z_before_grasp_correction
            self.entry_z_before_grasp_correction = None
            tracker = self.control["tracker"]
            if abs(tracker["z_m"] - original_z) > 0.002:
                self.arm_move(dict(joints=list(tracker["joints"]), z_m=original_z), purpose="entry_z")
                return
        if self.entry_legs:
            path, prefix, z_m = self.entry_legs[-1]
            legs = [[path, prefix]]
            for path, prefix, height in reversed(self.entry_legs[-16:-1]):
                if abs(height - z_m) > 1e-6:
                    break
                candidate = [*legs, [path, prefix]]
                try:
                    JointPath.join_retraces(candidate, self.solver.limits, smooth=True)
                except ValueError:
                    break  # Keep the measured handover between unjoinable curves.
                legs = candidate
            del self.entry_legs[-len(legs):]
            self.arm_move(dict(joints=legs[-1][0][0], z_m=z_m), purpose="entry_retrace")
            if len(legs) > 1:
                self.arm_command["retrace_legs"] = legs
            else:
                path, prefix = legs[0]
                self.arm_command.update(joint_path=path, reverse_prefix=prefix)
        else:
            self.retrace_home_sent = True
            tracker = self.control["tracker"]
            y_moved = abs(tracker["y_m"] - self.entry_start["y_m"]) > 0.002
            if y_moved:
                self.arm_move(self.entry_start, purpose="restore")
                return
            if (np.max(np.abs(np.asarray(tracker["joints"]) - self.entry_start["joints"])) > 0.002
                    or abs(tracker["z_m"] - self.entry_start["z_m"]) > 0.002):
                self.arm_move(dict(joints=self.entry_start["joints"], z_m=self.entry_start["z_m"]),
                              purpose="entry_retrace")

    def finish_entry(self, *, grasp_confirmed=False):
        if not self.entry_z_verified or not self.arm_done() or not self.ee_done():
            raise ValueError("grasp requires a completed entry and measured stop")
        if self.truss_arrival_pose is None:
            raise ValueError("stopped truss-arrival pose unavailable")
        self.entry_pending = False
        self.clear_entry_preview()
        self.entry_grasp_confirmed = grasp_confirmed
        tracker = self.control["tracker"]
        self.pull_start_pose = self.solver.forward_kinematics(tracker["joints"])
        self.pull_start_y = tracker["y_m"]
        self.retreat_motion = None
        bend_args, bend_frame = (), None
        if (self.cfg.get("grasp_calyx_lift_m", 0.0) > 0.0 and self.fruit_reference
                and self.frame is not None and self.frame.metadata.get("registered_pose")
                and time.monotonic() - self.last_processed <= self.cfg["maximum_observation_age_sec"]):
            roll_limits = self.ee.get("roll_limits_deg")
            if roll_limits is not None:
                bend_frame = self.planning_frame()
                bend_args = (self.ee["degrees"], roll_limits, self.fruit_reference)
        self.sweep_job = self.submit(
            "retreat", bend_frame, tracker["joints"], tracker["y_m"],
            tracker["z_m"], self.truss_arrival_pose, *bend_args,
        )
        self.sweep_token = self.session_token
        self.change("RETREAT_PRECHECK", "check 50 mm reverse pull and return to truss arrival before closing")

    def start_grasp(self, *, confirmed=False):
        self.ee_move("grasp", [self.plan["degrees"][0], *self.cfg["grasp_close_degrees"]])
        self.change("GRASPING", "target in measured grasp range; close fingers"
                    if confirmed else "individual finger contact")

    def grasp_after_retreat_precheck(self, stamp):
        if self.entry_grasp_confirmed:
            self.start_grasp(confirmed=True)
        elif self.entry_final_adjustment:
            self.get_logger().info("Final entry adjustment completed; closing on the checked path without another image check")
            self.start_grasp()
        else:
            self.wait_for_grasp_clearance(stamp)

    def wait_for_grasp_clearance(self, stamp, *, retry=False):
        self.grasp_clearance_after = stamp
        self.grasp_clearance_retry = retry
        self.grasp_clearance_wait_reason = None
        self.sweep_job = None
        self.change("GRASP_CLEARANCE", "check fresh closing clearance")

    def advance_grasp_clearance(self, now):
        if self.sweep_job is not None and self.sweep_job.done():
            result = self.worker_result(self.sweep_job)
            self.sweep_job = None
            self._async_job_kind = None
            self._async_job_started = None
            age = self.get_clock().now().nanoseconds / 1e9 - result["capture_stamp"]
            if 0 <= age <= self.cfg["maximum_observation_age_sec"] and result.get("target_wait"):
                self.grasp_clearance_wait_reason = result["target_wait"]
            elif 0 <= age <= self.cfg["maximum_observation_age_sec"]:
                if result["stem"] is None:
                    reference = result.get("fruit_reference")
                    if reference is not None:
                        self.fruit_reference = reference
                        self.selected_world = reference["centre_world"]
                        self.selected = reference["detection_index"]
                    self.start_grasp(confirmed=result.get("grasp_confirmed", False))
                    return
                obstacle = result["stem"]["obstacle"]["class_name"]
                reason = "neighbour_in_grasp" if obstacle == "tomato" else "stem_in_grasp"
                self.reject_grasp_clearance(f"{reason}: {obstacle}")
                return
            self.grasp_clearance_after = max(self.grasp_clearance_after, result["capture_stamp"])
        if now - self.started >= self.cfg["entry_reobserve_timeout_sec"]:
            self.reject_grasp_clearance(
                self.grasp_clearance_wait_reason or "fresh closing clearance unavailable"
            )
            return
        if (self.sweep_job is None and self.frame is not None
                and self.frame.stamp > self.grasp_clearance_after
                and self.frame.metadata.get("registered_pose")
                and now - self.last_processed <= self.cfg["maximum_observation_age_sec"]):
            tracker = self.control["tracker"]
            self.sweep_job = self.submit(
                "grasp_clearance", self.planning_frame(), tracker["joints"], tracker["y_m"],
                tracker["z_m"], self.ee["degrees"], self.fruit_reference,
                self.entry_recovery_closing,
            )

    def reject_grasp_clearance(self, reason):
        self.get_logger().info("Closing prevented: " + reason)
        if self.sweep_job is not None:
            self.sweep_job.cancel()
        self.sweep_job = None
        self._async_job_kind = None
        self._async_job_started = None
        if self.grasp_clearance_retry:
            self.start_grasp_retreat(False, reason=reason + "; retract with fingers open")
        else:
            # The final travelled prefix has not yet been added by a pause.
            progress = self.path_progress()
            if (self.arm_command.get("joint_path") and not self.arm_command.get("pause") and progress is not None
                    and (progress or self.motion["waypoint_fraction"] > 1e-5)):
                self.entry_legs.append((self.arm_command["joint_path"],
                                        [progress, self.motion["waypoint_fraction"]],
                                        self.arm_command["z_m"]))
            self.begin_entry_replan_return(self.selected_world, reason)

    def _tick_body(self):
        now = time.monotonic()
        stamp = self.get_clock().now().nanoseconds / 1e9
        try:
            if self.fusion_job is not None and self.fusion_job[0].done():
                job, scene = self.fusion_job
                self.fusion_job = None
                map_ms, add_ms, map_profile = (
                    self.worker_result(job) if scene == self.scene
                    else (0.0, 0.0, {})
                )
                if scene == self.scene and (
                    job is not self.approach_fusion
                    or (self.control and self.control["state"] == "APPROACH")
                ):
                    self.last_fusion = time.monotonic()
                self._timing_steps["fusion_worker_total_ms"] = map_ms + add_ms
                self.get_logger().info(
                    "pointcloud fusion completed map=%.1fms evidence=%.1fms "
                    "map_frame_ms={cad_point_generation:%.1f,image_projection:%.1f,"
                    "color_depth_extraction:%.1f,kdtree_matching:%.1f,other:%.1f,"
                    "total:%.1f,cad_points:%d,projected:%d,roi_pixels:%d,candidates:%d,"
                    "self_points:%d,exit:%s}"
                    % (
                        map_ms, add_ms,
                        map_profile.get("cad_point_generation_ms", 0.0),
                        map_profile.get("image_projection_ms", 0.0),
                        map_profile.get("color_depth_extraction_ms", 0.0),
                        map_profile.get("kdtree_matching_ms", 0.0),
                        map_profile.get("other_ms", 0.0),
                        map_profile.get("total_ms", map_ms),
                        map_profile.get("cad_point_count", 0),
                        map_profile.get("projected_point_count", 0),
                        map_profile.get("roi_pixel_count", 0),
                        map_profile.get("candidate_point_count", 0),
                        map_profile.get("self_point_count", 0),
                        map_profile.get("exit_reason", "unknown"),
                    )
                )
                if self._async_job_kind == "fusion":
                    self._async_job_started = None
                    self._async_job_kind = None
            if self.pending_frame is not None:
                fresh = self.pending_frame
                self.pending_frame = None
                registered = None
                if (
                    -0.05
                    <= stamp - fresh.stamp
                    <= self.cfg["maximum_observation_age_sec"]
                ):
                    registered = self._timed("register_pending_frame", self.register, fresh)
                    if registered is not None:
                        self.frame = registered
                        self.last_processed = now
                        previous = self.recent_stem_frames[-1] if self.recent_stem_frames else None
                        if ((previous is None or registered.stamp - previous.stamp >= 0.25)
                                and any(is_stem_detection(det) for det in registered.detections)):
                            self.recent_stem_frames.append(registered)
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
                self.collect_front_frame(fresh, registered)
            if self.front_frames:
                self.drain_front_frames(stamp)
            active = (
                self.control is not None
                and self.control["state"] == "GRABBING"
                and (self.control["session"], self.control["cycle"], self.control["request"])
                == self.session_token
                and now - self.received < 0.6
            )
            if active and self.phase not in (
                "WAIT_HANDOVER",
                "BLOCKED",
                "DONE",
                "EXHAUSTED",
                "TRUSS_SKIPPED",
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
                elif (self.ee and self.ee.get("requires_reenable")
                      and self.ee_command and self.ee_command["op"] in ("move", "grasp")):
                    self.change("BLOCKED", "EE stopped after telemetry or command lease loss")
                    self.arm_command = None
                elif self.motion and self.motion.get("error") and (
                    self.motion.get("session"), self.motion.get("cycle"), self.motion.get("request")
                ) == self.session_token:
                    self.change("BLOCKED", self.motion["error"])
                    self.arm_command = None
                ee_recovering = bool(
                    self.ee and self.ee.get("recovering_telemetry")
                    and not self.ee.get("fault") and now - self.ee_received < 0.5
                    and self.phase not in ("STOPPED", "FAULT", "BLOCKED")
                )
                if ee_recovering:
                    if self.phase == "ENTERING":
                        self.entry_status = "waiting for EE telemetry"
                        if (self.arm_command and self.arm_command["purpose"] == "entry_xy"
                                and not self.arm_command.get("pause")):
                            self.pause_entry()
                        else:
                            self.clear_entry_preview()
                elif self.phase in ("OBSERVE", "SETTLE"):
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
                        stopped and self.entry_count_truss >= self.cfg["maximum_entries_per_truss"]
                    ):
                        self.begin_exhausted_reset(
                            f"per-truss entry limit reached ({self.entry_count_truss})"
                        )
                    elif (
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
                        self.observation_capture_stamp = self.frame.stamp
                        self.job = self.submit_observation()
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
                                self.consume_observation(result)
                elif (
                    self.phase == "OPEN_PLANNING"
                    and self.sweep_job is not None
                    and self.sweep_job.done()
                ):
                    staging = self._timed("sweep_result", self.worker_result, self.sweep_job)
                    self._timing_steps["sweep_wall_ms"] = (
                        0.0 if self._async_job_started is None else
                        (time.monotonic() - self._async_job_started) * 1000.0
                    )
                    self.sweep_job = None
                    self._async_job_started = None
                    self._async_job_kind = None
                    if self.sweep_token == self.session_token:
                        self.entry_staging = staging if isinstance(staging, dict) else None
                        self.begin_opening()
                elif self.phase == "ENABLING" and self.ee_done():
                    if self.cfg.get("parallel_entry_staging_m", 0.0) > 0.0:
                        self.plan_opening()
                    else:
                        self.begin_opening()
                elif self.phase == "EXHAUSTED_ENABLING" and self.ee_done():
                    self.ee_move("move", self.cfg["initial_ee_degrees"])
                    self.change("EXHAUSTED_RESETTING_EE",
                                self.reset_terminal_reason + "; EE hold enabled; reset to initial angles")
                elif self.phase == "EXHAUSTED_RESETTING_EE" and self.ee_done():
                    self.arm_command = None
                    self.change(
                        self.reset_terminal_phase,
                        self.reset_terminal_reason + "; EE reset complete; resume search after homing",
                    )
                elif self.phase == "ENTRY_OPENING" and self.ee_done():
                    self.change("ENTERING", "entry opening and roll reached; confirm fresh fruit observation")
                    self.entry_wait_started = now
                    self.entry_stop_stamp = stamp
                    self.entry_no_match_since = None
                elif self.phase == "OPENING" and self.ee_done():
                    self.start_planned_entry()
                elif self.phase == "ENTERING":
                    if not self.ee or not self.ee.get("degrees") or now - self.ee_received > 0.5:
                        raise ValueError("EE measured pose stale during entry")
                    self.advance_entry(now)
                elif self.phase == "ENTRY_REPLAN_RETURN" and self.arm_done():
                    if not self.retrace_home_sent:
                        self.next_retrace_leg()
                    else:
                        self.finish_entry_replan_return()
                elif self.phase in (
                    "RETREATING",
                    "PULLING_Q1",
                    "RESTORING_RELEASE_POSE",
                    "RETURNING_TRUSS_ARRIVAL",
                    "RELEASING_YAW",
                ):
                    twist_done = (self.update_grasp_twist()
                                  if self.phase in ("RETREATING", "PULLING_Q1") else True)
                    if (self.arm_done()
                            and (self.phase != "PULLING_Q1" or twist_done)
                            and (self.phase != "RETURNING_TRUSS_ARRIVAL" or self.ee_done())):
                        self.index += 1
                        if self.index < len(self.route):
                            self.arm_move(self.route[self.index])
                        elif self.phase == "RETREATING":
                            self.record_retreat_pull()
                            self.route = [self.q1_waypoint]
                            self.index = 0
                            current_tracker = self.control["tracker"]
                            self.q1_start_stage_y = float(current_tracker["y_m"])
                            self.q1_start_tool = self._tool_centre(
                                current_tracker["joints"], current_tracker["y_m"],
                                current_tracker["z_m"]
                            )
                            self.arm_move(self.route[0])
                            self.change("PULLING_Q1", "50mm reverse pull complete; arm-only move toward Q1")
                        elif self.phase == "PULLING_Q1":
                            self.record_q1_retreat()
                            self.prepare_release()
                        elif self.phase == "RELEASING_YAW":
                            self.ee_move("move", self.cfg["initial_ee_degrees"])
                            self.change("RELEASING", "open over net")
                        elif self.phase == "RESTORING_RELEASE_POSE":
                            self.route = [self.return_waypoint]
                            self.index = 0
                            self.arm_move(self.route[0])
                            self.change("RETURNING_TRUSS_ARRIVAL", "release posture restored; return to saved truss arrival")
                        else:
                            self.record_truss_return()
                            self.arm_command = None
                            self.set_search_view(0.0)
                            self.change("SETTLE", "reobserve moved truss")
                elif self.phase == "VIEW_MOVING" and self.arm_done():
                    self.arm_command = None
                    self.last_fusion = 0.0
                    if self.front_return_needed:
                        self.front_return_needed = False
                        self.front_outbound = None
                        self.front_camera = None
                        self.set_search_view(0.0)
                        self.front_log("return_to_front", result="measured_stop")
                    else:
                        self.set_search_view(self.search_view_goal_deg)
                    self.change("SETTLE", "capture stopped new view")
                elif (self.phase == "RETREAT_PRECHECK" and self.sweep_job.done()
                      and self.arm_done() and self.ee_done()
                      and (self.entry_grasp_confirmed or self.entry_using_saved_route
                           or self.recent_target_visible(self.selected_world, now)
                           or ((self.fruit_reference or {}).get("partial_surface")
                               and self.entry_last_seen_at is not None
                               and now - self.entry_last_seen_at <= self.cfg["entry_sweep_max_age_sec"]))):
                    retreat_plan = self.worker_result(self.sweep_job)
                    self.pull_waypoint = retreat_plan["pull_waypoint"]
                    self.q1_waypoint = retreat_plan["q1_waypoint"]
                    self.return_waypoint = retreat_plan["return_waypoint"]
                    self.retreat_motion = dict(
                        requested_m=retreat_plan["requested_m"],
                        target_m=retreat_plan["planned_m"],
                        q1_requested_m=retreat_plan["q1_requested_m"],
                        q1_target_m=retreat_plan["q1_planned_m"],
                        initial_pull_m=retreat_plan["planned_m"],
                        pull_stage_travel_m=retreat_plan["pull_stage_travel_m"],
                        restore_stage_travel_m=retreat_plan["restore_stage_travel_m"],
                        stage_used=retreat_plan["stage_used"],
                        measured_m=None,
                        return_pose_joints=retreat_plan["return_pose_joints"],
                    )
                    if self.cfg.get("grasp_calyx_lift_m", 0.0) > 0.0:
                        bend = retreat_plan.get("calyx_bend", {"reason": "registered obstacle view unavailable"})
                        self.retreat_motion["calyx_bend"] = bend
                        self.get_logger().info(
                            f"Calyx bend precheck: {bend.get('lift_m', 0.0) * 1000:.1f}mm ({bend['reason']})"
                        )
                    self.get_logger().info(
                        "retreat plan: reverse-entry %.1fmm then Q1 %.1fmm, one endpoint each; Y pull=%.1fmm stage=%s"
                        % (self.retreat_motion["target_m"] * 1000,
                           self.retreat_motion["q1_target_m"] * 1000,
                           self.retreat_motion["pull_stage_travel_m"] * 1000,
                           self.retreat_motion["stage_used"])
                    )
                    self._async_job_kind = None
                    self._async_job_started = None
                    self.sweep_job = None
                    self.grasp_after_retreat_precheck(stamp)
                elif self.phase == "GRASP_CLEARANCE" and self.arm_done() and self.ee_done():
                    self.advance_grasp_clearance(now)
                elif self.phase == "GRASPING" and self.ee_done():
                    contacts = self.ee.get("contact", [False, False, False])
                    bilateral_contact = (
                        isinstance(contacts, list) and len(contacts) == 3
                        and bool(contacts[1]) and bool(contacts[2])
                    )
                    if bilateral_contact:
                        self.start_grasp_twist()
                    elif self.grasp_retries < self.cfg["grasp_no_contact_retries"]:
                        self.begin_grasp_retry()
                    else:
                        self.start_grasp_retreat(False)
                elif self.phase == "TWISTING":
                    self.advance_grasp_twist()
                elif self.phase == "CALYX_BENDING" and self.arm_done() and self.ee_done():
                    self.finish_calyx_bend()
                elif self.phase == "GRASP_RETRY_OPENING" and self.ee_done():
                    self.retry_open_stamp = self.ee.get("measurement_stamp") or self.ee["stamp"]
                    self.change("GRASP_RETRY_REOBSERVE", "gripper open; confirm the same fruit before correction")
                elif self.phase == "GRASP_RETRY_REOBSERVE":
                    self.reobserve_grasp_retry(now)
                elif self.phase == "GRASP_RETRY_CORRECTING" and self.arm_done():
                    self.wait_for_grasp_clearance(stamp, retry=True)
                elif (
                    self.phase in ("VIEW_PLANNING", "FRONT_VIEW_PLANNING")
                    and self.sweep_job is not None
                    and self.sweep_job.done()
                ):
                    front_view = self.phase == "FRONT_VIEW_PLANNING"
                    job = self.sweep_job
                    self._timing_steps["sweep_wall_ms"] = (
                        0.0 if self._async_job_started is None else
                        (time.monotonic() - self._async_job_started) * 1000.0
                    )
                    self.sweep_job = None
                    self._async_job_started = None
                    self._async_job_kind = None
                    if self.sweep_token == self.session_token:
                        try:
                            result = self._timed("sweep_result", self.worker_result, job)
                        except ValueError as exc:
                            if not front_view:
                                raise
                            self.advance_front_candidate("view_path_unavailable", detail=str(exc))
                            return
                        if not self.sim and not self.cfg["calibration_valid"]:
                            raise ValueError(
                                "view motion requires verified hand-eye calibration"
                            )
                        tracker = self.control["tracker"]
                        origin = self.observation_tracker
                        if (not tracker.get("stopped")
                                or np.max(np.abs(np.asarray(tracker["joints"]) - origin["joints"])) > 0.01
                                or any(abs(tracker[k] - origin[k]) > 0.002 for k in ("y_m", "z_m"))):
                            raise ValueError("view start differs from measured pose")
                        angle = result["angle_deg"]
                        self.follow_observation_view(result)
                        if front_view:
                            self.front_outbound = dict(
                                angle=angle, joints=self.arm_command["joint_path"],
                                y_m=origin["y_m"], z_m=origin["z_m"],
                                centre=self.truss_center_world,
                            )
                            if "y_m" in result:
                                self.front_outbound["y_goal_m"] = result["y_m"]
                            self.front_log("view_candidate", side=self.front_side(), angle_deg=angle,
                                           result="accepted", joint_margin_deg=result["joint_margin_deg"])
                elif self.phase == "RELEASING" and self.release_fingers_open():
                    if self.grasp_confidence == "bilateral_load":
                        self.excluded.append(self.selected_world)
                        self.prefer_front = False
                        self.alternative_probe_used = False
                        self.replan_target_world = None
                        self.entry_replans = 0
                        self.view_angles_tried.clear()
                        self.front_camera = None
                    else:
                        anchor = self.fruit_selection_world or self.selected_world
                        retry = self.can_retry_from_side(anchor)
                        self.defer_current_fruit("no bilateral grasp confirmed after retries and release")
                        if retry:
                            self.replan_target_world = anchor
                            self.entry_retry_view_pending = True
                        # The return is to the saved frontal pose. Keep the
                        # view history for this failed fruit, but rebuild the camera reference.
                        self.front_camera = None
                    self.fruit_count += 1
                    if self.front_reference is not None:
                        self.front_step = 0 if self.front_side() == "left" else 2
                        self.front_outbound = None
                        self.front_direct_pending = True
                    self.new_scene()
                    self.route = [self.return_waypoint]
                    self.index = 0
                    self.arm_move(self.route[0])
                    self.change(
                        "RETURNING_TRUSS_ARRIVAL",
                        "fingers open over net; restore saved truss-arrival pose while resetting roll",
                    )
                limit = float(self.cfg.get(
                    "commissioning_timeout_sec" if self.phase == "CALIBRATION"
                    else "phase_timeout_sec", 180.0
                ))
                if self.phase in ("RETREATING", "PULLING_Q1"):
                    limit = float(self.cfg.get("retreat_timeout_sec", limit))
                if now - self.started > limit:
                    raise ValueError("harvest phase timeout: " + self.phase)
            elif self.phase not in (
                "WAIT_HANDOVER",
                "BLOCKED",
                "DONE",
                "EXHAUSTED",
                "TRUSS_SKIPPED",
                "RESULT_UNKNOWN",
                "STOPPED",
                "FAULT",
            ):
                self.stop("supervisor heartbeat expired")
            if self.phase in (
                "STOPPED", "FAULT", "BLOCKED", "RESULT_UNKNOWN", "DONE",
                "EXHAUSTED", "TRUSS_SKIPPED",
            ):
                self.arm_command = None
                if self.ee_command and self.ee_command["op"] != "stop":
                    self.ee_move("stop")
            if self.ee_command:
                self._timed(
                    "ee_command_publish",
                    self.ee_pub.publish,
                    String(data=json.dumps(
                        _json_native(dict(self.ee_command, stamp=stamp))
                    )),
                )
                if self.ee_command["op"]=="stop":self.ee_command=None
            if self.arm_command and active:
                self._timed(
                    "arm_command_publish",
                    self.arm_pub.publish,
                    String(data=json.dumps(
                        _json_native(dict(self.arm_command, stamp=stamp))
                    )),
                )
        except (ValueError, RuntimeError, KeyError, TypeError, OverflowError) as exc:
            if isinstance(exc, BrokenProcessPool):
                self.new_pool()
            self.fusion_job = None
            if self.phase == "VIEW_PLANNING":
                self.begin_view_search_return(
                    "alternate view planning failed after %d moves: %s"
                    % (len(self.view_angles_tried), str(exc))
                )
                self.arm_command = None
                # Keep the EE reset command from begin_view_search_return.
                if self.phase not in (
                    "EXHAUSTED_ENABLING", "EXHAUSTED_RESETTING_EE", "TRUSS_SKIPPED"
                ):
                    self.ee_move("stop")
            else:
                if self.front_return_needed:
                    self.front_log("return_to_front", result="rejected", reason=str(exc))
                self.new_scene()
                self.change("BLOCKED", str(exc))
                self.arm_command = None
                self.ee_move("stop")
        self.publish_state(now)

    def publish_state(self, now):
        # A phase belongs to the handover that the worker actually accepted.
        # The latest patrol message may refer to a request still waiting for
        # measured tracker acknowledgement.
        session, cycle, request = self.session_token or (None, None, None)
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
            session=session,
            cycle=cycle,
            request=request,
            fruit_count=self.fruit_count,
            truss_entries=self.entry_count_truss,
            deferred_fruit_count=len(self.deferred_fruits),
            search_view_deg=self.search_view_deg,
            grasp_confidence=self.grasp_confidence,
            truss_center_world=self.truss_center_world,
            front_truss=(None if self.front_reference is None else dict(
                side=self.front_side(), returning=self.front_return_needed,
                view_angle_deg=None if self.front_outbound is None else self.front_outbound["angle"],
            )),
            plan=self.plan,
            planning_job=self._async_job_kind,
            retreat=self.retreat_motion,
            entry_progress=self.index,
            entry_status=self.entry_status,
            entry_using_saved_route=self.entry_using_saved_route,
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
            String(data=json.dumps(_json_native(payload), allow_nan=False)),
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
        desired_yaw = math.radians(self.cfg["release_overall_yaw_deg"])
        limits = self.solver.limits
        inset = np.minimum(math.radians(1.0), (limits[:, 1] - limits[:, 0]) / 2.0)
        waypoint = np.clip(q, limits[:, 0] + inset, limits[:, 1] - inset)
        raw_q3 = desired_yaw - float(waypoint[0]) - float(waypoint[1])
        q3_low, q3_high = limits[2] + inset[2] * np.array([1.0, -1.0])
        equivalent = [raw_q3 + 2.0 * math.pi * turns for turns in range(-2, 3)]
        feasible = [angle for angle in equivalent if q3_low <= angle <= q3_high]
        if feasible:
            target = min(feasible, key=lambda angle: abs(angle - float(q[2])))
        else:
            target = float(np.clip(raw_q3, q3_low, q3_high))
            self.get_logger().warning(
                "90deg release yaw cannot be reached at current q1/q2; use nearest q3 limit"
            )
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
        self.change(
            "RELEASING_YAW",
            "set overall hand yaw to %.1fdeg at the pull endpoint (q3=%.1fdeg)"
            % (self.cfg["release_overall_yaw_deg"], math.degrees(target)),
        )

    def _tool_centre(self, joints, y, z):
        return tool_pose(
            self.solver, np.asarray(joints, dtype=float), float(y), float(z),
            self.robot["target"], self.cfg,
        )[:3, 3]

    def record_truss_return(self):
        tracker = self.control["tracker"]
        home = self.truss_arrival_pose
        home_q = np.asarray(home["joints"], dtype=float)
        home_joint_error_deg = np.degrees(np.asarray(tracker["joints"]) - home_q).tolist()
        home_y_error_m = float(tracker["y_m"] - home["y_m"])
        home_z_error_m = float(tracker["z_m"] - home["z_m"])
        self.retreat_motion.update(
            return_home_joint_error_deg=home_joint_error_deg,
            return_home_y_error_m=home_y_error_m,
            return_home_z_error_m=home_z_error_m,
        )
        self.get_logger().info(
            "returned to truss-arrival pose; q error deg=%s Y error=%.1fmm Z error=%.1fmm"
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

    def record_q1_retreat(self):
        tracker = self.control["tracker"]
        end_tool = self._tool_centre(
            tracker["joints"], tracker["y_m"], tracker["z_m"]
        )
        start = np.asarray(self.q1_start_tool, dtype=float)
        vector = start[:2] - np.array([0.0, self.q1_start_stage_y], dtype=float)
        norm = float(np.linalg.norm(vector))
        direction = vector / max(norm, 1e-9)
        delta = start[:2] - end_tool[:2]
        measured = float(delta @ direction)
        cross_track = float(np.linalg.norm(delta - measured * direction))
        self.retreat_motion.update(q1_measured_m=measured,
                                   q1_cross_track_m=cross_track)
        self.get_logger().info(
            "arm-only Q1 retreat complete: measured=%.1fmm requested=%.1fmm cross-track=%.1fmm"
            % (1000 * measured, 1000 * self.retreat_motion["q1_target_m"],
               1000 * cross_track)
        )



def main(args=None):
    rclpy.init(args=args)
    node = GrabHarvest()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.stop("shutdown")
        node.pool.shutdown(wait=False, cancel_futures=True)
        node.match_receiver.close()
        node.match_sender.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
