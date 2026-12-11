#!/usr/bin/env python3
"""Realtime tomato detector with D405 tracking and standalone D435 preview.

The legacy spelling in the requested module name is retained intentionally.
Far approach uses horizontal pixel error and bounded forward velocity without
metric depth. Confirmed near depth enables standoff control. Opt-in discrete Z
correction holds XY while the Z axis moves.
"""
import math
import json
from collections import deque
import threading
import time
import sys
import traceback
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Bool, Empty, String
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from .modules.cluster_observer import selection_roi_ratio
from .modules.image_servo import ImageServo, resolve_weights, robust_depth, rotation, deduplicate_masks


def _positive(value, name):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be positive and finite")
    return value


class RealtimeRipeness:
    """Visible-surface red fraction; independent of the legacy ripeness judge."""
    def __init__(self, cfg):
        if not isinstance(cfg, dict):
            raise ValueError('ripeness must be a mapping')
        self.enabled = cfg.get('enabled', True)
        if type(self.enabled) is not bool:
            raise ValueError('ripeness.enabled must be true or false')

        def fraction(name, default):
            raw = cfg.get(name, default)
            value = float(raw)
            if isinstance(raw, bool) or not math.isfinite(value) or not 0 <= value <= 1:
                raise ValueError(f'ripeness.{name} must be finite within 0..1')
            return value

        def integer(name, default, low, high):
            value = cfg.get(name, default)
            if type(value) is not int or not low <= value <= high:
                raise ValueError(f'ripeness.{name} must be an integer within {low}..{high}')
            return value

        self.threshold = fraction('ripe_threshold', .60)
        self.margin = fraction('uncertainty_margin', .05)
        if self.margin > min(self.threshold, 1-self.threshold):
            raise ValueError('ripeness threshold +/- uncertainty_margin must stay within 0..1')
        self.hue_low_max = integer('hue_low_max', 10, 0, 178)
        self.hue_high_min = integer('hue_high_min', 170, 1, 179)
        if self.hue_low_max >= self.hue_high_min:
            raise ValueError('ripeness red hue bands must not overlap')
        self.min_saturation = integer('min_saturation', 60, 1, 255)
        self.min_value = integer('min_value', 40, 1, 255)
        self.min_mask_pixels = integer('min_mask_pixels', 200, 1, 100000000)
        self.min_valid_pixels = integer('min_valid_pixels', 100, 1, 100000000)
        self.min_valid_fraction = fraction('min_valid_fraction', .50)
        erosion = integer('mask_erode_px', 1, 0, 10)
        self.kernel = np.ones((2*erosion+1, 2*erosion+1), np.uint8) if erosion else None

        calyx = cfg.get('calyx_filter', {})
        if not isinstance(calyx, dict) or type(calyx.get('enabled', False)) is not bool:
            raise ValueError('ripeness.calyx_filter must be a mapping with a boolean enabled')
        self.calyx_enabled = calyx.get('enabled', False)
        self.calyx_min_diameter_px = _positive(calyx.get('min_fruit_diameter_px', 24),
                                              'ripeness.calyx_filter.min_fruit_diameter_px')
        self.calyx_max_area_fraction = _positive(calyx.get('max_area_fraction', .12),
                                                'ripeness.calyx_filter.max_area_fraction')
        if self.calyx_max_area_fraction >= 1:
            raise ValueError('ripeness.calyx_filter.max_area_fraction must be below 1')

    def _calyx_mask(self, roi, mask, fruit_area, red_hue, stem_nearby):
        diameter = 2 * math.sqrt(fruit_area / math.pi)
        if diameter < self.calyx_min_diameter_px:
            return None
        max_area = self.calyx_max_area_fraction * fruit_area
        green = cv2.inRange(roi, (35, self.min_saturation, self.min_value), (95, 255, 255))
        green[(mask == 0) | red_hue] = 0
        count, labels, stats, _ = cv2.connectedComponentsWithStats(green)
        candidates = [label for label in range(1, count)
                      if max(6, .006 * fruit_area) <= stats[label, cv2.CC_STAT_AREA] <= max_area
                      and max(stats[label, cv2.CC_STAT_WIDTH:cv2.CC_STAT_HEIGHT+1]) <= .52 * diameter]
        if not candidates:
            return None

        # Zero padding defines the true boundary even if the fruit touches the crop.
        fruit_distance = cv2.distanceTransform(np.pad(mask, 1), cv2.DIST_L2, 3)[1:-1, 1:-1]
        green_distance = cv2.distanceTransform(np.pad(green, 1), cv2.DIST_L2, 3)[1:-1, 1:-1]
        selected = np.zeros(count, dtype=bool)
        for label in candidates:
            x, y, width, height, _ = stats[label]
            box = np.s_[y:y+height, x:x+width]
            component = labels[box] == label
            depth_from_edge = fruit_distance[box][component]
            width_estimate = 2 * green_distance[box][component].max()
            if width_estimate > .22 * diameter:
                continue
            connected_to_stem = stem_nearby is not None and np.any(stem_nearby[box] & component)
            # A thin region reaching in from a localized base is stronger evidence
            # than green that only follows the fruit boundary.
            rooted_inward = (depth_from_edge.min() <= 1.5 and depth_from_edge.max() >= .10 * diameter
                             and max(width, height) >= 1.8 * width_estimate
                             and np.count_nonzero(depth_from_edge <= 1.5) <= .25 * len(depth_from_edge))
            selected[label] = connected_to_stem or rooted_inward
        if not np.any(selected) or stats[selected, cv2.CC_STAT_AREA].sum() > max_area:
            return None
        return selected[labels]

    def estimate(self, hsv, mask, *, stem_nearby=None, calyx_contours=None):
        result = dict(metric='red_fraction_of_valid_mask_pixels', score=None,
                      is_ripe=None, status='UNKNOWN', reason='mask_missing',
                      threshold=self.threshold, uncertainty_margin=self.margin,
                      mask_pixels=0, sample_pixels=0, valid_pixels=0,
                      valid_fraction=None, red_pixels=0,
                      calyx_excluded_pixels=0, score_before_calyx_filter=None)
        if not self.enabled:
            return dict(result, status='DISABLED', reason='disabled')
        if mask is None:
            return result  # Do not substitute a bbox containing background.
        mask = np.asarray(mask)
        if mask.shape != hsv.shape[:2] or not np.isfinite(mask).all():
            return dict(result, reason='invalid_mask')
        mask = mask.astype(np.uint8)
        mask_pixels = int(np.count_nonzero(mask))
        result['mask_pixels'] = mask_pixels
        if mask_pixels < self.min_mask_pixels:
            return dict(result, reason='mask_too_small')
        x, y, width, height = cv2.boundingRect(mask)
        region = np.s_[y:y+height, x:x+width]
        fruit_mask = mask[region]
        sample = fruit_mask
        if self.kernel is not None:
            sample = cv2.erode(sample, self.kernel, borderType=cv2.BORDER_CONSTANT, borderValue=0)
        sample = sample.astype(bool)
        sample_pixels = int(np.count_nonzero(sample))
        result['sample_pixels'] = sample_pixels
        if sample_pixels < self.min_valid_pixels:
            return dict(result, reason='eroded_mask_too_small')
        roi = hsv[region]
        hue, saturation, value = roi[..., 0], roi[..., 1], roi[..., 2]
        valid = sample & (saturation >= self.min_saturation) & (value >= self.min_value)
        valid_pixels = int(np.count_nonzero(valid))
        valid_fraction = valid_pixels/sample_pixels
        result.update(valid_pixels=valid_pixels, valid_fraction=valid_fraction)
        if valid_pixels < self.min_valid_pixels or valid_fraction < self.min_valid_fraction:
            return dict(result, reason='insufficient_color_pixels')
        red_hue = (hue <= self.hue_low_max) | (hue >= self.hue_high_min)
        red_pixels = int(np.count_nonzero(valid & red_hue))
        score = red_pixels/valid_pixels
        if self.calyx_enabled:
            calyx = self._calyx_mask(roi, fruit_mask, mask_pixels, red_hue,
                                     None if stem_nearby is None else stem_nearby[region])
            if calyx is not None:
                excluded = valid & calyx
                removed = int(np.count_nonzero(excluded))
                remaining = valid_pixels - removed
                remaining_sample = sample_pixels - removed
                if (removed and remaining >= self.min_valid_pixels and
                        remaining / remaining_sample >= self.min_valid_fraction):
                    result.update(calyx_excluded_pixels=removed, score_before_calyx_filter=score,
                                  sample_pixels=remaining_sample, valid_pixels=remaining,
                                  valid_fraction=remaining / remaining_sample)
                    score = red_pixels / remaining
                    if calyx_contours is not None:
                        contours, _ = cv2.findContours(excluded.astype(np.uint8), cv2.RETR_EXTERNAL,
                                                       cv2.CHAIN_APPROX_SIMPLE, offset=(x, y))
                        calyx_contours.extend(contours)
        if score >= self.threshold+self.margin:
            status, is_ripe = 'RIPE', True
        elif score < self.threshold-self.margin:
            status, is_ripe = 'UNRIPE', False
        else:
            status, is_ripe = 'UNCERTAIN', None
        return dict(result, score=score, red_pixels=red_pixels,
                    is_ripe=is_ripe, status=status, reason='ok')


class RealtimeTomatoDetector(Node):
    def __init__(self):
        super().__init__("vision_service_realtime")
        self.declare_parameter("camera_view", "d405")
        camera_view = self.get_parameter("camera_view").value.lower()
        if camera_view not in ("d405", "d435"):
            raise ValueError("camera_view must be d405 or d435")
        self.scout_preview_only = camera_view == "d435"
        self.camera_label = camera_view.upper()
        default_config = (Path(get_package_share_directory("vision_pkg")) / "config" /
                          ("vision_grab_harvest.yaml" if self.scout_preview_only else "realtime_detector.yaml"))
        self.declare_parameter("config_file", str(default_config))
        config_file = self.get_parameter("config_file").value
        if not config_file:
            raise RuntimeError(f"config_file is empty; expected {default_config}")
        self.config_path = Path(config_file).expanduser().resolve()
        with self.config_path.open(encoding="utf-8") as stream:
            self.config = yaml.safe_load(stream)
        if not isinstance(self.config, dict):
            raise ValueError("realtime detector config must be a YAML mapping")
        cfg = self.config
        scout_cfg = None
        if self.scout_preview_only:
            patrol_cfg = cfg["patrol"]
            scout_cfg = patrol_cfg["scout_camera"]
            cfg = cfg["tracking"]

        self.camera_cfg = scout_cfg if self.scout_preview_only else cfg["camera"]
        self.detector_cfg = cfg["detector"]
        self.target_cfg = cfg["target"]
        rate = scout_cfg["inference_rate_hz"] if self.scout_preview_only else cfg["processing_rate_hz"]
        self.rate_hz = _positive(rate, "inference rate")
        if not self.scout_preview_only and not 10.0 <= self.rate_hz <= 20.0:
            raise ValueError("processing_rate_hz must be between 10 and 20 Hz")
        self.width, self.height = int(self.camera_cfg["width"]), int(self.camera_cfg["height"])
        self.camera_fps = int(self.camera_cfg["fps"])
        self.frame_timeout = _positive(self.camera_cfg.get("frame_timeout_sec", 2.0),
                                       "camera.frame_timeout_sec")
        self.reconnect_interval = _positive(self.camera_cfg.get("reconnect_interval_sec", 3.0),
                                            "camera.reconnect_interval_sec")
        self.last_camera_reconnect = -math.inf
        self.camera_reconnect_count = 0
        if min(self.width, self.height, self.camera_fps) <= 0:
            raise ValueError("camera width, height and fps must be positive")

        self.class_name = str(self.detector_cfg.get("tomato_class_name", "tomato"))
        display_classes = self.detector_cfg.get('display_classes', [self.class_name])
        if (not isinstance(display_classes, list) or not display_classes or
                any(not isinstance(name, str) or not name.strip() for name in display_classes)):
            raise ValueError('detector.display_classes must be a nonempty list of class names')
        self.display_classes = list(dict.fromkeys([self.class_name, *display_classes]))
        visualization = cfg.get('visualization', {})
        if not isinstance(visualization, dict):
            raise ValueError('visualization must be a mapping')
        self.show_segmentation = visualization.get('show_segmentation', True)
        if type(self.show_segmentation) is not bool:
            raise ValueError('visualization.show_segmentation must be true or false')
        self.mask_alpha = float(visualization.get('mask_alpha', .35))
        if not math.isfinite(self.mask_alpha) or not 0 <= self.mask_alpha <= 1:
            raise ValueError('visualization.mask_alpha must be finite within 0..1')
        self.ripeness = RealtimeRipeness(cfg.get('ripeness', {}))
        self.confidence = float(self.detector_cfg.get("confidence", 0.25))
        self.iou = float(self.detector_cfg.get("iou", 0.45))
        self.duplicate_cfg = self.detector_cfg.get('duplicate_masks', {})
        if not isinstance(self.duplicate_cfg,dict) or type(self.duplicate_cfg.get('enabled',False)) is not bool:
            raise ValueError('detector.duplicate_masks.enabled must be boolean')
        for name,default,maximum in [('mask_iou',.95,1.),('box_iou',.90,1.),('center_distance_px',3.,10.)]:
            value=float(self.duplicate_cfg.get(name,default))
            if not math.isfinite(value) or not 0 < value <= maximum:
                raise ValueError('invalid duplicate mask threshold: '+name)
        self.last_detection_duplicates = 0
        self.image_size = int(self.detector_cfg.get("image_size", 640))
        self.declare_parameter("synthetic_camera", False)
        self.declare_parameter("show_window", True)
        self.declare_parameter("record_video", False)
        self.declare_parameter("video_output", "")
        self.declare_parameter("video_fps", 15.0)
        self.synthetic = bool(self.get_parameter("synthetic_camera").value)
        self.show_window = bool(self.get_parameter("show_window").value)
        self.record_video = bool(self.get_parameter("record_video").value)
        self.video_output = str(self.get_parameter("video_output").value).strip()
        self.video_fps = float(self.get_parameter("video_fps").value)
        if not math.isfinite(self.video_fps) or not 1.0 <= self.video_fps <= 60.0:
            raise ValueError("video_fps must be within 1..60")
        if self.record_video and self.video_output and not self.video_output.lower().endswith(".mp4"):
            raise ValueError("video_output must use the .mp4 extension")
        self.video_writer = None
        self.video_frame_count = 0
        self.video_started_at = None
        self.video_last_frame = None
        self.pipeline = None
        self.window_created = False
        self.diag = {}
        self.frame_count = 0
        self.last_rate_log = time.monotonic()
        self.last_direction_log = time.monotonic()
        self.direction_log_anchor = None
        self.direction_pose_sample = None
        self.rate_samples = []
        self.window_name = ("D435 tomato realtime" if self.scout_preview_only
                            else str(cfg.get("window_name", "D405 tomato realtime")))
        self.declare_parameter('cutting_enabled', False)
        self.cut_scene = None
        self.cut_ee = None
        self.cut_reset_requested = False
        self.pose_z_history = deque(maxlen=100)
        if not self.scout_preview_only and self.get_parameter('cutting_enabled').value:
            from .cutting.scene import CutScene
            self.cut_scene = CutScene(cfg)
            self.cut_scene_pub = self.create_publisher(String, '/harvest_cut/scene', 1)
            self.cut_control_pub = self.create_publisher(String, '/end_effector/auto/key', 1)
            self.cut_ee_sub = self.create_subscription(String, '/end_effector/auto/state', self._cut_ee_callback, 1)
            self.cut_key_sub = self.create_subscription(String, '/harvest_cut/select', self._cut_select_callback, 1)
            self.cut_intent_sub = self.create_subscription(String, '/harvest_cut/intent', self._cut_intent_callback, 1)

        if self.scout_preview_only and self.synthetic:
            raise ValueError("camera_view=d435 requires a real camera")
        weights = resolve_weights(self.config_path, self.detector_cfg["weights"])
        self.device = "synthetic"
        self.half_precision = False
        if not self.synthetic:
            import torch
            device = self.detector_cfg.get("device", "auto")
            self.device = (0 if torch.cuda.is_available() else "cpu") if device == "auto" else device
            self.half_precision = bool(self.detector_cfg.get("half_precision", False)) and (
                torch.cuda.is_available() and str(self.device).lower() != "cpu"
            )
            self._load_detector(weights)

        if self.scout_preview_only:
            from .modules.cluster_observer import ClusterObserver

            self.scout_roi = selection_roi_ratio(patrol_cfg["selection"], "d435")
            self.preview_observer = ClusterObserver(
                patrol_cfg["clusters"], self.width, self.height,
                detection_window_sec=patrol_cfg["selection"].get("detection_window_sec", 2.0),
            )
            self._open_realsense("D435", color_only=True)
            self.get_logger().info(
                f"D435 preview: weights={weights}, target={self.rate_hz:g} Hz, "
                f"device={self.device}, half_precision={self.half_precision}"
            )
            self._show_status("Waiting for D435 frames")
            return

        matrix = np.asarray(self.target_cfg["camera_to_end_effector"], dtype=float)
        if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
            raise ValueError("camera_to_end_effector must be a finite 4x4 matrix")
        if not np.allclose(matrix[3], [0., 0., 0., 1.], atol=1e-8):
            raise ValueError("camera_to_end_effector last row must be [0,0,0,1]")
        self.servo = ImageServo(self.target_cfg, self.width, self.height)
        self.camera_to_ee = matrix
        self.frame_id = str(self.target_cfg["frame_id"])
        self.declare_parameter('y_stage_enabled', False)
        self.y_stage_enabled = bool(self.get_parameter('y_stage_enabled').value)
        if self.y_stage_enabled:
            self.frame_id = str(cfg['y_stage_tracking'].get('world_frame_id', 'tracking_base'))
        self.y_stage_sample = None
        self.y_stage_sub = (self.create_subscription(
            String, '/arm_xy/y/state', self.y_stage_state_callback, 5)
            if self.y_stage_enabled else None)
        self.fixed_z_m = float(self.target_cfg["fixed_z_m"])
        self.camera_reference_yaw = math.radians(float(
            self.target_cfg.get("camera_reference_yaw_deg", 100.0)))
        if not math.isfinite(self.camera_reference_yaw):
            raise ValueError("camera_reference_yaw_deg must be finite")
        self.depth_radius = int(self.target_cfg.get("depth_patch_radius_px", 5))
        self.max_depth = _positive(self.target_cfg.get("max_depth_m", 2.0), "max_depth_m")
        self.actual_max_age = _positive(self.target_cfg.get("actual_max_age_sec", 0.25),
                                        "actual_max_age_sec")
        self.last_cycle_error_log = 0.0

        self.declare_parameter("harvest_cycle_enabled", False)
        self.harvest_enabled = bool(self.get_parameter("harvest_cycle_enabled").value)
        self.harvest_status = None
        self.harvest_main_token = None
        self.harvest_mode = "WAITING_STATE" if self.harvest_enabled else "DISABLED"
        self.harvest_state_sub = self.create_subscription(String, "/arm_xy/harvest/state",
            self.harvest_state_callback, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                                  reliability=ReliabilityPolicy.RELIABLE))
        self.declare_parameter('z_tracking_enabled', False)
        self.z_enabled = bool(self.get_parameter('z_tracking_enabled').value)
        self.z_status = None
        self.actual_z_m = self.fixed_z_m
        self.grab_tool_points = None
        self.grab_tool_points_received = 0.0
        self.create_subscription(String, "/grab/tool_points", self.grab_tool_points_callback, 1)
        self.ready = False
        self.pose_history = deque(maxlen=100)
        self.sim_world = None
        self.last_capture = None
        self.last_frame_time = time.monotonic()
        self.was_using_scout = False
        self.actual_pose = None
        self.actual_received_at = None
        self.actual_sub = self.create_subscription(
            PoseStamped, '/arm_xy/world_actual' if self.y_stage_enabled else str(self.target_cfg.get("actual_topic", "/arm_xy/actual")),
            self.actual_callback, qos_profile_sensor_data)
        self.goal_pub = self.create_publisher(
            PoseStamped, '/arm_xy/world_goal' if self.y_stage_enabled else str(self.target_cfg.get("goal_topic", "/arm_xy/goal")), 1)
        self.hold_pub = self.create_publisher(Empty, "/arm_xy/hold", 1)
        self.xy_hold_pub = self.create_publisher(Empty, '/arm_xy/xy_hold', 1)
        self.vision_hold_pub = self.create_publisher(String, '/arm_xy/vision_hold', 1)
        self.diag_pub = self.create_publisher(String, "/vision/servo_diagnostics", 10)
        self.ready_sub = self.create_subscription(Bool, "/arm_xy/ready", self.ready_callback,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        if self.z_enabled:
            self.z_pub = self.create_publisher(String, '/arm_xy/z/pixel_observation', 1)
            self.z_sub = self.create_subscription(String, '/arm_xy/z/state',
                self.z_state_callback, 1)

        if self.synthetic:
            self.color_intrinsics = rs.intrinsics()
            self.color_intrinsics.width, self.color_intrinsics.height = self.width, self.height
            self.color_intrinsics.fx = self.color_intrinsics.fy = 600.
            self.color_intrinsics.ppx, self.color_intrinsics.ppy = self.width/2., self.height/2.
            self.depth_scale = .0001
        else:
            self._open_d405()
        # Warmup is included in initial FPS. Slow results fail the age check.
        # ROS pose reception runs separately; camera/inference/HighGUI stay on main.
        self.get_logger().info(
            f"Realtime tomato detector started: weights={weights}, target={self.rate_hz:g} Hz, "
            f"device={self.device}, python={sys.executable}, "
            f"half_precision={self.half_precision}, "
            f"tracking_class={self.class_name}, display_classes={self.display_classes}, "
            f"masks={self.show_segmentation}, goal={'/arm_xy/world_goal' if self.y_stage_enabled else self.target_cfg.get('goal_topic', '/arm_xy/goal')}")
        self.get_logger().info(
            f'Ripeness enabled={self.ripeness.enabled}, red-fraction threshold={self.ripeness.threshold:.2f}, '
            f'uncertainty_margin={self.ripeness.margin:.2f}; display/diagnostics only')
        self.get_logger().warning(
            "XY output uses the camera transform relative to the configured reference yaw "
            f"({math.degrees(self.camera_reference_yaw):.2f} deg) and live "
            f"{'/arm_xy/world_actual' if self.y_stage_enabled else '/arm_xy/actual'} pose; "
            "no detection or stale arm pose means no new goal")
        self._show_status("Waiting for D405 frames" if not self.synthetic else "Starting synthetic camera")
        self.declare_parameter('mission_enabled', False)
        self.declare_parameter('mission_config', '')
        self.declare_parameter('d435_scout_enabled', False)
        self.mission = None
        if self.get_parameter('mission_enabled').value:
            if self.cut_scene is not None or self.harvest_enabled or not self.y_stage_enabled:
                raise ValueError('Patrol requires Y stage tracking and exclusive mission ownership')
            from .modules.patrol_vision import PatrolVision
            self.mission = PatrolVision(self, self.get_parameter('mission_config').value)
        # Optional read-only side channel: preserve sole D405/model ownership.
        self.declare_parameter('publish_hook_observations', False)
        self.declare_parameter('hook_peduncle_confidence', self.confidence)
        self.hook_peduncle_confidence=float(self.get_parameter('hook_peduncle_confidence').value)
        if not 0<self.hook_peduncle_confidence<=1:
            raise ValueError('hook_peduncle_confidence must be in (0,1]')
        self.hook_observations = None
        if self.get_parameter('publish_hook_observations').value:
            from .hook.io import ObservationPublisher
            self.hook_observations = ObservationPublisher(self)

    def _load_detector(self, weights):
        model_type = str(self.detector_cfg.get('model_type', 'yolo')).lower()
        if model_type == 'yolo':
            from ultralytics import YOLO
            self.model = YOLO(str(weights))
        elif model_type == 'yoloe':
            from ultralytics import YOLOE
            self.model = YOLOE(str(weights))
            # Encode the text once at startup, using the supplied local encoder.
            # get_text_pe applies the model's own projection before set_classes.
            encoder_setting = self.detector_cfg.get('text_encoder_weights')
            if encoder_setting:
                from ultralytics.nn.text_model import MobileCLIPTS
                if not str(getattr(self.model.model, 'text_model', '')).startswith('mobileclip2:'):
                    raise ValueError('text_encoder_weights expects a MobileCLIP2 YOLOE model')
                encoder_path = resolve_weights(self.config_path, encoder_setting)
                model_device = next(self.model.model.parameters()).device
                self.model.model.clip_model = MobileCLIPTS(device=model_device, weight=str(encoder_path))
                try:
                    embeddings = self.model.model.get_text_pe(self.display_classes, cache_clip_model=True)
                    self.model.set_classes(self.display_classes, embeddings)
                finally:
                    del self.model.model.clip_model
            else:
                self.model.set_classes(self.display_classes)
        else:
            raise ValueError('detector.model_type must be yolo or yoloe')
        if self.class_name.lower() not in {str(name).lower() for name in self.model.names.values()}:
            raise ValueError(f'Detector does not contain target class {self.class_name!r}')
        available = {str(name).lower() for name in self.model.names.values()}
        if self.cut_scene is not None:
            required = {'tomato', 'peduncle', 'main-stem'}
            if self.model.task != 'segment' or not required <= available:
                raise ValueError('Cutting observation requires a segmentation model with tomato, peduncLe and main-stem classes')
            if not required <= {name.lower() for name in self.display_classes}:
                raise ValueError('Cutting requires tomato, peduncLe and main-stem in detector.display_classes')
        missing = [name for name in self.display_classes if name.lower() not in available]
        if missing:
            raise ValueError(f'Detector does not contain display classes: {missing}')

    def _open_d405(self):
        self._open_realsense("D405")

    def _open_realsense(self, camera_label, *, color_only=False):
        wanted_serial = str(self.camera_cfg.get("serial_number", "")).strip()
        wanted_pid_text = str(self.camera_cfg.get("usb_product_id", "0b5b")).strip()
        try:
            wanted_pid = int(wanted_pid_text, 16)
        except ValueError as exc:
            raise ValueError("camera.usb_product_id must be a hexadecimal USB product ID") from exc
        try:
            context = rs.context()
            devices = list(context.query_devices())
        except RuntimeError as exc:
            raise RuntimeError(
                "RealSense SDK could not enumerate USB devices. Check librealsense/udev "
                f"setup and device permissions. SDK error: {exc}") from exc
        matches = []
        found = []
        for device in devices:
            serial = (device.get_info(rs.camera_info.serial_number)
                      if device.supports(rs.camera_info.serial_number) else "unknown")
            product = (device.get_info(rs.camera_info.product_id)
                       if device.supports(rs.camera_info.product_id) else "unknown")
            product_line = (device.get_info(rs.camera_info.product_line)
                            if device.supports(rs.camera_info.product_line) else "unknown")
            name = (device.get_info(rs.camera_info.name)
                    if device.supports(rs.camera_info.name) else "unknown")
            found.append(f"name={name} product={product} line={product_line} serial={serial}")
            try:
                pid = int(str(product), 16)
            except ValueError:
                continue
            matched = pid == wanted_pid and (not wanted_serial or serial == wanted_serial)
            if matched:
                matches.append((device, serial, product, product_line))
        if len(matches) != 1:
            visibility = (f"SDK-visible devices: {found}" if found else
                          "RealSense SDK returned zero devices")
            raise RuntimeError(
                f"Expected one {camera_label} (USB product ID {wanted_pid:04x}, "
                f"serial={wanted_serial or 'auto'}), found {len(matches)} match(es). "
                f"{visibility}. If lsusb lists 8086:{wanted_pid:04x} but this list is "
                "empty, the USB device is visible to Linux but not to librealsense; "
                "check the installed SDK, its udev rules, and USB permissions, then "
                "unplug/replug the camera. Check camera config only if another SDK-visible "
                "device is listed.")
        device, self.camera_serial, product, product_line = matches[0]
        for sensor in device.query_sensors():
            if sensor.supports(rs.option.global_time_enabled):
                sensor.set_option(rs.option.global_time_enabled, 1.)
        def start_pipeline(color_format):
            config = rs.config()
            config.enable_device(self.camera_serial)
            config.enable_stream(rs.stream.color, self.width, self.height,
                                 color_format, self.camera_fps)
            if not color_only:
                config.enable_stream(rs.stream.depth, self.width, self.height,
                                     rs.format.z16, self.camera_fps)
            pipeline = rs.pipeline(context)
            try:
                profile = pipeline.start(config)
            except Exception:
                try:
                    pipeline.stop()
                except RuntimeError:
                    pass
                raise
            return pipeline, profile

        try:
            self.pipeline, self.profile = start_pipeline(rs.format.bgr8)
            self.camera_color_format = 'BGR8'
        except RuntimeError as bgr_error:
            # Some D405 USB/profile combinations expose YUYV but not BGR8.
            # Fall back only for an explicit format-negotiation failure; do not
            # hide USB-busy, disconnect, or other camera-start errors.
            detail = str(bgr_error)
            if 'Failed to resolve the request' not in detail or 'BGR8' not in detail or 'YUYV' not in detail:
                raise
            self.get_logger().warning(
                f'{camera_label} does not expose BGR8 at the requested profile; '
                'retrying with YUYV and converting frames to BGR for inference')
            self.pipeline, self.profile = start_pipeline(rs.format.yuyv)
            self.camera_color_format = 'YUYV'
        if not color_only:
            self.align = rs.align(rs.stream.color)
            self.color_intrinsics = rs.video_stream_profile(
                self.profile.get_stream(rs.stream.color)).get_intrinsics()
            self.depth_scale = self.profile.get_device().first_depth_sensor().get_depth_scale()
        self.last_frame_time = time.monotonic()
        self.get_logger().info(
            f"Opened RealSense product={product} line={product_line}, "
            f"serial={self.camera_serial}, "
            f"{'color' if color_only else 'color/depth'}={self.width}x{self.height}@{self.camera_fps}fps, "
            f"color_format={self.camera_color_format}"
            + ("" if color_only else f", depth_scale={self.depth_scale:g}m/unit"))

    def _stop_camera(self):
        pipeline, self.pipeline = self.pipeline, None
        if pipeline is not None:
            try:
                pipeline.stop()
            except RuntimeError as exc:
                self.get_logger().warning(f"RealSense stop after disconnect: {exc}")

    def _maybe_reconnect_camera(self):
        """Reopen a lost SDK pipeline on the camera/main thread, without USB reset."""
        now = time.monotonic()
        if (now - self.last_frame_time < self.frame_timeout or
                now - self.last_camera_reconnect < self.reconnect_interval):
            return
        self.last_camera_reconnect = now
        self.camera_reconnect_count += 1
        self.get_logger().warning(
            f"No D405 frames for {now-self.last_frame_time:.1f}s; "
            f"reopening camera (attempt {self.camera_reconnect_count}). "
            "Check USB disconnect/errors with journalctl -k.")
        self._hold('camera_reconnecting')
        self._show_status("D405 disconnected/no frames; reconnecting. Check USB cable/hub.")
        self._stop_camera()
        try:
            self._open_d405()
        except RuntimeError as exc:
            self.diag['camera_reconnect_error'] = str(exc)
            self.get_logger().warning(f"D405 reopen failed: {exc}")
            self._stop_camera()
            return
        self.last_capture = None
        self.get_logger().info("D405 reopened; waiting for a fresh synchronized image before sending goals")

    def harvest_state_callback(self, msg):
        try:
            data = json.loads(msg.data)
            state, sequence, stamp = data['state'], int(data['sequence']), float(data['stamp'])
            if state not in ('STARTUP', 'APPROACH', 'HARVEST_HOLD', 'LIFTING', 'Z_HOMING',
                             'CYCLE_READY', 'RETURNING', 'RETURNED', 'FAULT', 'DISABLED') or not math.isfinite(stamp):
                return
            if self.harvest_status is not None and stamp <= self.harvest_status[3]:
                return
            self.harvest_status = (state, sequence, time.monotonic(), stamp)
        except (ValueError, KeyError, TypeError):
            return

    def harvest_allows_vision(self):
        if not getattr(self, 'harvest_enabled', False):
            return True
        status = self.harvest_status
        if status is None or time.monotonic()-status[2] > .5 or abs(self.get_clock().now().nanoseconds/1e9-status[3]) > .5:
            self.harvest_mode = 'WAITING_STATE'
            self.harvest_main_token = None
            return False
        state, sequence = status[:2]
        token = (state, sequence)
        if state == 'APPROACH' and token != self.harvest_main_token:
            # Reset association/distance only on explicit approach entry, on the
            # camera thread. Subscription callbacks never touch servo state.
            self.servo = ImageServo(self.target_cfg, self.width, self.height)
            self.last_capture = None
        self.harvest_main_token = token
        self.harvest_mode = state
        return state == 'APPROACH'

    def ready_callback(self, msg):
        self.ready = msg.data

    def y_stage_state_callback(self, msg):
        try:
            state = json.loads(msg.data)
            position = state.get('position_m')
            # YAxisNode nests Pico homing telemetry under `firmware`; older
            # status producers may expose `homed` at the top level. Accept the
            # nested value when the compatibility field is absent.
            homed = state.get('homed')
            if homed is None:
                firmware = state.get('firmware')
                homed = firmware.get('homed') if isinstance(firmware, dict) else None
            if (homed is not True or position is None or
                    not math.isfinite(float(position)) or not math.isfinite(float(state['stamp']))):
                return
            if self.y_stage_sample is None or float(state['stamp']) > self.y_stage_sample[0]:
                self.y_stage_sample = (float(state['stamp']), float(position), time.monotonic())
        except (ValueError, KeyError, TypeError):
            return

    def z_state_callback(self, msg):
        try:
            data = json.loads(msg.data)
            if (not isinstance(data['xy_inhibited'], bool) or not isinstance(data['homed'], bool) or
                    not math.isfinite(float(data['stamp'])) or
                    data.get('control_mode') != 'pixel' or
                    not all(math.isfinite(float(data[k])) for k in ('trigger_ratio', 'stop_ratio')) or
                    not 0 < data['stop_ratio'] < data['trigger_ratio'] <= 1.):
                return
            if self.z_status is None or data['stamp'] > self.z_status[0]['stamp']:
                self.z_status = (data, time.monotonic())
        except (ValueError, KeyError, TypeError):
            return

    def actual_callback(self, msg):
        if msg.header.frame_id != self.frame_id:
            return
        p, q = msg.pose.position, msg.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in values):
            return
        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if abs(norm - 1.0) > 1e-3:
            return
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if not stamp or abs(q.x) > 1e-3 or abs(q.y) > 1e-3:
            return
        if self.pose_history and stamp <= self.pose_history[-1][0]:
            return
        self.pose_history.append((stamp, np.asarray([p.x, p.y, yaw])))
        self.pose_z_history.append((stamp, p.z))
        self.actual_pose = (p.x, p.y, yaw)
        self.actual_z_m = p.z
        self.actual_received_at = time.monotonic()

    def _tomato_detections(self, result):
        """Compatibility entry point: only fruit can enter the arm tracker."""
        return [det for det in self._display_detections(result)
                if det['class_name'].lower() == self.class_name.lower()]

    def _display_detections(self, result):
        self.last_detection_duplicates = 0
        if result.boxes is None or len(result.boxes) == 0:
            return []
        boxes = result.boxes.xyxy.cpu().numpy()
        classes = result.boxes.cls.cpu().numpy().astype(int)
        scores = result.boxes.conf.cpu().numpy()
        names = result.names
        mask_polygons = result.masks.xy if result.masks is not None else None
        detections = []
        allowed = {name.lower() for name in self.display_classes}
        for i, (box, class_id, score) in enumerate(zip(boxes, classes, scores)):
            class_name = str(names[int(class_id)])
            if class_name.lower() not in allowed:
                continue
            x1, y1, x2, y2 = [int(round(v)) for v in box]
            mask = None
            if mask_polygons is not None and i < len(mask_polygons):
                # Ultralytics' .xy polygons are already rescaled to the original
                # frame; resizing masks.data directly would distort letterboxing.
                mask = np.zeros((self.height, self.width), dtype=np.uint8)
                polygon = np.asarray(mask_polygons[i], dtype=np.float32)
                if polygon.ndim == 2 and polygon.shape[0] >= 3:
                    polygon[:, 0] = np.clip(polygon[:, 0], 0, self.width - 1)
                    polygon[:, 1] = np.clip(polygon[:, 1], 0, self.height - 1)
                    cv2.fillPoly(mask, [np.rint(polygon).astype(np.int32)], 1)
                mask = mask.astype(bool)
                ys, xs = np.nonzero(mask)
                if xs.size:
                    u, v = float(np.mean(xs)), float(np.mean(ys))
                else:
                    continue  # Empty segmentation is not a valid object center.
            else:
                u, v = (x1+x2)/2., (y1+y2)/2.
            if 0 <= u < self.width and 0 <= v < self.height:
                distance2 = (u-self.width/2.)**2 + (v-self.height/2.)**2
                detections.append({"box": (x1, y1, x2, y2), "center": (u, v),
                                   "distance2": distance2, "confidence": float(score),
                                   "class_name": class_name, "class_id": int(class_id),
                                   "mask": mask, "center_source": "mask" if mask is not None else "bbox"})
        duplicate_cfg = getattr(self,'duplicate_cfg',{})
        if duplicate_cfg.get('enabled',False):
            filtered = deduplicate_masks(detections,
                float(duplicate_cfg.get('mask_iou',.95)),float(duplicate_cfg.get('box_iou',.90)),
                float(duplicate_cfg.get('center_distance_px',3.)))
            self.last_detection_duplicates = len(detections)-len(filtered)
            return filtered
        return detections

    def _depth_at(self, depth_image, u, v, mask):
        return robust_depth(depth_image, mask, (u, v), self.depth_scale, self.target_cfg)

    def _annotate_ripeness(self, image, detections):
        # Work on the original frame so overlays cannot affect the color score.
        fruits = [det for det in detections
                  if det.get('class_name', self.class_name).lower() == self.class_name.lower()]
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV) if self.ripeness.enabled and fruits else None
        self.calyx_contours = []
        calyx_contours = self.calyx_contours if self.show_window or self.record_video else None
        stem_nearby = None
        if hsv is not None and self.ripeness.calyx_enabled:
            for det in detections:
                mask = det.get('mask')
                if det.get('class_name', '').casefold() == 'peduncle' and mask is not None:
                    if stem_nearby is None:
                        stem_nearby = np.zeros(image.shape[:2], dtype=np.uint8)
                    stem_nearby |= mask
            if stem_nearby is not None:
                stem_nearby = cv2.dilate(stem_nearby, np.ones((5, 5), np.uint8)).astype(bool)
        summaries = []
        for det in fruits:
            det['ripeness'] = self.ripeness.estimate(hsv, det.get('mask'), stem_nearby=stem_nearby,
                                                      calyx_contours=calyx_contours)
            summaries.append(dict(center=[float(v) for v in det['center']],
                                  bbox=[float(v) for v in det['box']], **det['ripeness']))
        self.diag.update(ripeness_enabled=self.ripeness.enabled,
                         ripeness_threshold=self.ripeness.threshold,
                         tomato_ripeness=summaries)

    def _capture_pose(self, stamp):
        history = list(self.pose_history)
        if not history:
            return None, None
        nearest = min(history, key=lambda item: abs(item[0]-stamp))
        gap = abs(nearest[0]-stamp)
        if gap > self.target_cfg['pose_sync_tolerance_sec']:
            return None, gap
        for (ta, pa), (tb, pb) in zip(history, history[1:]):
            if ta <= stamp <= tb and tb-ta <= 2*self.target_cfg['pose_sync_tolerance_sec']:
                delta = pb-pa
                delta[2] = (delta[2]+math.pi) % (2*math.pi)-math.pi
                return pa + delta*((stamp-ta)/(tb-ta)), gap
        return nearest[1].copy(), gap

    def _record_camera_direction(self, pose, stamp, target):
        """Record signed image-right and measured camera-motion quantities."""
        if pose is None:
            return
        camera_rotation = self.servo.camera_rotation(float(pose[2]))
        right = np.asarray(camera_rotation[:2, 0], dtype=float)
        norm = float(np.linalg.norm(right))
        if not math.isfinite(norm) or norm < 1e-9:
            return
        right /= norm
        offset = self.camera_to_ee[:3, 3]
        camera_origin = pose[:2] + rotation(pose[2] - self.servo.reference)[:2] @ offset
        values = dict(camera_right_axis_arm_base=right.tolist(),
                      camera_origin_arm_base_xy_m=camera_origin.tolist(),
                      direction_frame=self.frame_id,
                      direction_sign_convention={
                          'pixel_error_u_px': 'positive means target is right in image',
                          'camera_right_command_m': 'positive means camera moves right',
                          'camera_right_measured_step_m': 'positive means measured camera moved right'})
        if self.direction_pose_sample is not None:
            previous_stamp, previous_origin, previous_right = self.direction_pose_sample
            if stamp <= previous_stamp:
                return
            values['camera_right_measured_step_m'] = float(
                np.dot(camera_origin - previous_origin, previous_right))
        self.direction_pose_sample = (stamp, camera_origin, right)

        command_m = None
        if target is not None:
            target_origin = target[:2] + rotation(target[2] - self.servo.reference)[:2] @ offset
            command_m = float(np.dot(target_origin - camera_origin, right))
            values.update(camera_right_command_m=command_m, camera_right_command_direction=(
                'RIGHT' if command_m > 1e-7 else 'LEFT' if command_m < -1e-7 else 'NEGLIGIBLE'))

        now = time.monotonic()
        if self.direction_log_anchor is None:
            self.direction_log_anchor = (camera_origin, right)
            self.last_direction_log = now
        elif now - self.last_direction_log >= 1.0:
            anchor_origin, anchor_right = self.direction_log_anchor
            moved_right_m = float(np.dot(camera_origin - anchor_origin, anchor_right))
            values['camera_right_measured_interval_m'] = moved_right_m
            self.get_logger().info(
                '[XY_DIRECTION] '
                f"track={self.diag.get('track_id')} "
                f"error_u_px={self.diag.get('pixel_error_u_px')} "
                f"command_right_mm={None if command_m is None else round(1000*command_m, 3)} "
                f"measured_right_mm={round(1000*moved_right_m, 3)} "
                f"command={values.get('camera_right_command_direction', 'NONE')} "
                '(positive=right, negative=left)')
            self.direction_log_anchor = (camera_origin, right)
            self.last_direction_log = now
        self.diag.update(values)

    def _synthetic_frame(self):
        if getattr(self,'mission',None) is not None:
            return self.mission.synthetic_frame()
        # A fixed world target, projected through the MOVING measured camera.
        # This is a camera simulation, not a prerecorded sequence of goals.
        image = np.full((self.height, self.width, 3), 35, np.uint8)
        depth = np.zeros((self.height, self.width), np.uint16)
        if not self.pose_history or not self.ready:
            return image, depth, [], self.get_clock().now().nanoseconds/1e9
        _, pose = self.pose_history[-1]
        stamp = self.get_clock().now().nanoseconds/1e9
        r = self.servo.camera_rotation(pose[2])
        z = self.actual_z_m if getattr(self, 'z_enabled', False) else self.fixed_z_m
        origin = np.r_[pose[:2], z] + rotation(pose[2]-self.servo.reference) @ self.camera_to_ee[:3, 3]
        if self.sim_world is None:
            sim = self.config.get('simulation', {})
            self.sim_world = origin + r @ np.asarray(sim.get('initial_target_camera_m', [.025, .015, .25]))
        point = r.T @ (self.sim_world-origin)
        if point[2] <= 0:
            return image, depth, [], stamp
        u, v = rs.rs2_project_point_to_pixel(self.color_intrinsics, point.tolist())
        detections = []
        if 10 <= u < self.width-10 and 10 <= v < self.height-10:
            mask = np.zeros((self.height, self.width), np.uint8)
            cv2.circle(mask, (round(u), round(v)), 12, 1, -1)
            depth[mask.astype(bool)] = round(point[2]/self.depth_scale)
            image[mask.astype(bool)] = (0, 0, 220)
            detections = [dict(box=(u-12, v-12, u+12, v+12), center=(u, v), confidence=.99,
                               mask=mask.astype(bool), center_source='synthetic')]
        return image, depth, detections, stamp

    def _publish_goal(self, xy_yaw):
        if getattr(self, 'mission', None) is not None:
            self.mission.goal = list(map(float, xy_yaw))
            return
        x, y, yaw = xy_yaw
        msg = PoseStamped()
        # Preserve the observation stamp: tracker must not mistake old inference
        # for a newly captured goal.
        sec = int(self.capture_stamp)
        msg.header.stamp.sec = sec
        msg.header.stamp.nanosec = int((self.capture_stamp-sec)*1e9)
        msg.header.frame_id = self.frame_id
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.position.z = self.actual_z_m if getattr(self, 'z_enabled', False) else self.fixed_z_m
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw/2.), math.cos(yaw/2.)
        self.goal_pub.publish(msg)

    def _z_observation(self, pixel, pose, stamp, image_height):
        """Depth-free pixel feedback; move only between the outer/inner bands."""
        status = self.z_status
        ros_now = self.get_clock().now().nanoseconds/1e9
        if (status is None or time.monotonic()-status[1] > .5 or
                abs(ros_now-status[0]['stamp']) > .5):
            return 'z_state_unavailable', False
        self.diag['z_phase'] = status[0]['phase']
        if not status[0]['homed']:
            return 'z_not_homed', False
        if status[0].get('control_mode') != 'pixel':
            return 'z_control_mode_mismatch', False
        ray = rs.rs2_deproject_pixel_to_point(self.color_intrinsics, self.servo.pixel.tolist(), 1.)
        direction = self.servo.vertical_pixel_direction(ray, pose[2])
        if direction is None:
            return 'uncontrollable_vertical_geometry', False
        error = float(pixel[1]-self.servo.pixel[1])
        height = int(image_height)
        trigger = height*status[0]['trigger_ratio']
        stop = height*status[0]['stop_ratio']
        self.diag.update(vertical_error_px=error, z_trigger_px=trigger, z_stop_px=stop,
                         z_control_mode='pixel', z_depth_required=False)
        payload = dict(frame_id=self.frame_id, capture_stamp=stamp,
                       error_px=error, image_height=height, direction_per_error=direction,
                       track_id=self.servo.track_id)
        if getattr(self, 'mission', None) is not None:
            self.mission.z = [error, height, direction]
        else:
            self.z_pub.publish(String(data=json.dumps(payload, allow_nan=False)))
        simultaneous = status[0].get('simultaneous_xyz', False)
        if getattr(self, 'y_stage_enabled', False) and not simultaneous:
            return 'parallel_z_not_ready', False
        if status[0]['xy_inhibited'] or (not simultaneous and abs(error) >= trigger):
            # Keep observations flowing during Z moves, but freeze the XY servo
            # velocity and never generate a backlog of planar targets.
            self.servo.hold()
            self.diag['reason'] = 'z_motion_hold'
            return None, True
        return None, False

    def _hold(self, reason, xy_only=False):
        if getattr(self,'mission',None) is not None:
            self.mission.goal=None
            if not xy_only:
                self.mission.z=None
        if getattr(self, 'mission', None) is not None and not self.mission.allow:
            self.servo.hold()
            self.diag.update(reason=reason, hold_scope='mission_motion_inhibited')
            return
        if self.cut_scene is not None and self.config['cutting']['observation_only']:
            self.diag.update(reason=reason, hold_scope='observation_only')
            return
        self.servo.hold()
        if reason not in ('confirming_near_depth', 'near_depth_unstable_hold', 'locking_initial_distance'):
            transient_lock_loss = (reason == 'target_lost_or_ambiguous' and
                                   getattr(self, 'mission', None) is not None and
                                   self.servo.keep_depth_on_lock_gap)
            self.servo.reject_approach_observation(preserve_depth=transient_lock_loss)
        if self.servo.distance is None and reason != 'locking_initial_distance':
            self.servo.depths.clear()
        if xy_only:
            self.xy_hold_pub.publish(Empty())
        elif reason != 'approach_target_changed' or getattr(self, 'mission', None) is not None:
            # The supervised path skips/reobserves an ambiguous target. Do not
            # route that planner condition through the legacy all-axis stop.
            self.vision_hold_pub.publish(String(data=json.dumps(dict(
                stamp=self.get_clock().now().nanoseconds/1e9, reason=reason))))
        else:
            self.hold_pub.publish(Empty())
        self.diag['reason'] = reason
        self.diag['hold_scope'] = 'xy_only' if xy_only else 'all_axes'
        self.diag['hold_recoverable'] = not xy_only and (
            reason != 'approach_target_changed' or getattr(self, 'mission', None) is not None)
        # A single rejected frame can stop Z. The 5-second FPS summary cannot
        # explain that event, so record its reason and measurements at source.
        if reason != 'arm_not_ready' and not reason.startswith('harvest_'):
            now = time.monotonic()
            times = getattr(self, 'hold_reason_log_times', {})
            if now-times.get(reason, -math.inf) >= 1.:
                times[reason] = now
                self.hold_reason_log_times = times
                fields = ('capture_stamp', 'observation_age_sec', 'pose_gap_sec',
                          'track_id', 'detection_count', 'pixel_error', 'depth_m',
                          'previous_z_depth_m', 'z_phase')
                context = {key: self.diag.get(key) for key in fields}
                self.get_logger().warning(
                    f"Vision hold requested: reason={reason} scope={self.diag['hold_scope']}; "
                    + json.dumps(context, default=str))

    def _color_image(self, frame):
        pixels = np.asanyarray(frame.get_data())
        if getattr(self, "camera_color_format", "BGR8") == "YUYV":
            # librealsense can expose packed YUYV as uint16 HxW or uint8 Hx2W.
            packed = pixels.view(np.uint8).reshape(self.height, self.width, 2)
            return cv2.cvtColor(packed, cv2.COLOR_YUV2BGR_YUY2)
        return pixels.copy()

    def _process_d435_preview(self):
        from .modules.patrol_vision import draw_scout_roi

        try:
            frames = self.pipeline.poll_for_frames() if self.pipeline is not None else None
        except RuntimeError as exc:
            self.get_logger().warning(f"D435 capture failed: {exc}", throttle_duration_sec=3.0)
            self._stop_camera()
            frames = None
        color = frames.get_color_frame() if frames else None
        now = time.monotonic()
        if not color:
            if now - self.last_frame_time >= self.frame_timeout:
                self._show_status("Waiting for D435 color frames")
                if now - self.last_camera_reconnect >= self.reconnect_interval:
                    self.last_camera_reconnect = now
                    self._stop_camera()
                    try:
                        self._open_realsense("D435", color_only=True)
                    except RuntimeError as exc:
                        self.get_logger().warning(f"D435 reopen failed: {exc}")
            return
        self.last_frame_time = now
        image = self._color_image(color)
        result = self.model.predict(
            source=image, imgsz=self.image_size, conf=self.confidence,
            iou=self.iou, device=self.device,
            quantize=16 if self.half_precision else None, verbose=False,
        )[0]
        detections = self._display_detections(result)
        self._annotate_ripeness(image, detections)
        fruits = [det for det in detections
                  if det["class_name"].lower() == self.class_name.lower()]
        groups, _ = self.preview_observer.update(fruits, now, use_depth=False)
        self._draw_detection_masks(image, detections)
        self._draw_detection_labels(image, detections)
        draw_scout_roi(image, self.scout_roi, groups)
        self._show_window(image)

    def process_frame(self):
        if getattr(self, "scout_preview_only", False):
            self._process_d435_preview()
            return
        cycle_start = time.monotonic()
        self.diag = dict(reason='waiting_frame', synthetic=self.synthetic,
                         target_pixel=self.servo.pixel.tolist(), desired_distance_m=self.servo.distance,
                         goal_yaw_rad=self.servo.yaw, vertical_controlled=getattr(self, 'z_enabled', False))
        allow_approach = (self.mission.begin() if getattr(self, 'mission', None) is not None
                          else self.harvest_allows_vision())
        scout_active = bool(not self.synthetic and getattr(self, 'mission', None) is not None
                            and self.mission.scout_inference_active())
        self.diag['harvest_state'] = getattr(self, 'harvest_mode', 'DISABLED')
        try:
            if scout_active:
                self.was_using_scout = True
                self.diag['reason'] = 'd435_scout_active'
                self.mission.process_scout()
                preview = self.mission.scout_preview
                if preview is not None:
                    self._show_window(preview.copy())
                else:
                    self._show_status('Waiting for D435 scout observations')
                return
            if self.was_using_scout:
                self.was_using_scout = False
                # Start the capture watchdog when D405 polling resumes.
                self.last_frame_time = time.monotonic()
                self.mission.scout_preview = None
            if self.synthetic:
                if self.cut_scene is not None and self.actual_pose is not None:
                    if not hasattr(self, 'cut_simulation'):
                        from .cutting.simulation import SyntheticCluster
                        self.cut_simulation = SyntheticCluster(self.config)
                    p = self.actual_pose
                    c = self.color_intrinsics
                    image, depth_image, detections, stamp = self.cut_simulation.frame(
                        [p[0], p[1], self.actual_z_m, p[2]], [c.fx, c.fy, c.ppx, c.ppy],
                        self.get_clock().now().nanoseconds/1e9, self.width, self.height,
                        severed_at=(self.cut_scene.authorized['point']
                            if self.config['cutting'].get('simulate_severance', False)
                            and self.cut_scene.authorized is not None
                            and self.cut_scene.intent.get('phase') in
                                ('VERIFY', 'RETREAT', 'RETRACTING', 'OPENING', 'RESULT_OBSERVE', 'DONE') else None))
                else:
                    image, depth_image, detections, stamp = self._synthetic_frame()
                display_detections = detections
                if self.cut_scene is not None:
                    detections = [d for d in display_detections if d.get('class_name', 'tomato').lower() == 'tomato']
            else:
                frames = self.pipeline.poll_for_frames() if self.pipeline is not None else None
                if not frames:
                    if time.monotonic()-self.last_frame_time > self.target_cfg['observation_max_age_sec']:
                        self._hold('camera_timeout')
                    self._show_status("Waiting for D405 color/depth frames. No arm goal is sent.")
                    self._maybe_reconnect_camera()
                    return
                # RGB-only approach does not require a depth frame to align.
                aligned = (frames if self.servo.image_approach_enabled and not frames.get_depth_frame()
                           else self.align.process(frames))
                color_frame, depth_frame = aligned.get_color_frame(), aligned.get_depth_frame()
                if not color_frame or (not depth_frame and not (
                        getattr(self, 'z_enabled', False) or self.servo.image_approach_enabled)):
                    self._hold('missing_color_or_depth')
                    self._show_status("D405 color or depth frame missing; no arm goal is sent.")
                    self._maybe_reconnect_camera()
                    return
                image = self._color_image(color_frame)
                depth_image = np.asanyarray(depth_frame.get_data()) if depth_frame else None
                self.last_frame_time = time.monotonic()
                domain = color_frame.get_frame_timestamp_domain()
                if domain not in (rs.timestamp_domain.system_time, rs.timestamp_domain.global_time):
                    self._hold('camera_timestamp_not_global')
                    self._show_status('Waiting for RealSense global timestamp synchronization')
                    return
                # SDK global timestamp is Unix milliseconds; map wall to ROS
                # clock. Physical camera with use_sim_time is unsupported.
                stamp = color_frame.get_timestamp()/1000. + self.get_clock().now().nanoseconds/1e9-time.time()
                result = self.model.predict(source=image, imgsz=self.image_size,
                    conf=min(self.confidence,self.hook_peduncle_confidence) if self.hook_observations else self.confidence,
                    iou=self.iou, device=self.device,
                    quantize=16 if self.half_precision else None,
                    verbose=False)[0]
                if self.hook_observations and result.boxes is not None and self.hook_peduncle_confidence!=self.confidence:
                    import torch
                    thresholds=torch.full_like(result.boxes.conf,self.confidence)
                    for ident,name in self.model.names.items():
                        if str(name).casefold()=='peduncle':
                            thresholds[result.boxes.cls==ident]=self.hook_peduncle_confidence
                    result=result[result.boxes.conf>=thresholds]
                display_detections = self._display_detections(result)
                # Stems are visualization only. Never let them become XY/Z
                # tracking targets or satisfy fruit arrival conditions.
                detections = [det for det in display_detections
                              if det['class_name'].lower() == self.class_name.lower()]
            self._annotate_ripeness(image, display_detections)
            self.last_frame_time = time.monotonic()
            self.capture_stamp = float(stamp)
            now = self.get_clock().now().nanoseconds/1e9
            age = now-stamp
            pose, gap = self._capture_pose(stamp)
            self.diag.update(capture_stamp=stamp, observation_age_sec=age, pose_gap_sec=gap,
                             actual_pose=None if pose is None else pose.tolist(),
                             detection_count=len(detections),
                             duplicate_masks_removed=getattr(self,'last_detection_duplicates',0),
                             displayed_detection_count=len(display_detections),
                             class_counts={name: sum(det.get('class_name', self.class_name).lower() == name.lower()
                                                     for det in display_detections)
                                           for name in self.display_classes})
            can_associate = (allow_approach and self.ready and -.02 <= age <= self.target_cfg['observation_max_age_sec']
                             and pose is not None and self.pose_history
                             and now-self.pose_history[-1][0] <= self.actual_max_age
                             and (self.last_capture is None or stamp > self.last_capture))
            if self.cut_scene is not None:
                if self.cut_reset_requested:
                    self.cut_scene.lock.reset()
                    self.cut_reset_requested = False
                selected = self.cut_scene.select(display_detections, stamp) if (
                    -.02 <= age <= self.target_cfg['observation_max_age_sec']) else None
                if selected is not None:
                    self.servo.track = selected
                    self.servo.track_id = self.cut_scene.lock.ident
                    self.servo.seen = stamp
                self.diag['vision_epoch'] = self.cut_scene.lock.epoch
                z_sample = min(list(self.pose_z_history), key=lambda p: abs(p[0]-stamp)) if self.pose_z_history else None
                cut_pose = None if pose is None or z_sample is None else [float(pose[0]), float(pose[1]), z_sample[1], float(pose[2])]
                ee = self.cut_ee
                c = self.color_intrinsics
                if not hasattr(self, 'cut_camera') or self.cut_camera.intrinsics is not c:
                    from .cutting.camera import CameraModel
                    self.cut_camera = CameraModel(c)
                fresh = (cut_pose is not None and gap <= self.config['cutting']['perception']['pose_sync_sec']
                    and abs(z_sample[0]-stamp) <= self.config['cutting']['perception']['pose_sync_sec']
                    and -.02 <= age <= self.config['cutting']['perception']['observation_max_age_sec'])
                if self.config['cutting']['observation_only']:
                    fresh = -.02 <= age <= self.config['cutting']['perception']['observation_max_age_sec']
                # Observation-only mode can analyse without EE telemetry; it grants no motion.
                scene = self.cut_scene.evaluate(display_detections, selected,
                    None if depth_image is None else depth_image.astype(float)*self.depth_scale,
                    self.cut_camera, cut_pose, stamp,
                    None if ee is None or time.monotonic()-ee[1] >
                        self.config['cutting']['perception']['ee_feedback_max_age_sec'] else ee[0], fresh)
                self.cut_scene_pub.publish(String(data=json.dumps(scene, allow_nan=False)))
            elif getattr(self, 'mission', None) is not None:
                selected = self.mission.select(detections, depth_image, stamp, age, pose)
            else:
                selected = self.servo.select(detections, stamp) if can_associate else None
            if getattr(self, 'hook_observations', None) is not None:
                mission = getattr(self, 'mission', None)
                patrol = None
                if mission is not None and mission.current is not None:
                    patrol = {key: mission.current[key] for key in ('session', 'cycle', 'mode')}
                    cycle = (patrol['session'], patrol['cycle'], mission.current.get('target_id'),
                             mission.current.get('target_fruit_id'))
                    if getattr(self, '_hook_packet_cycle', None) != cycle:
                        self._hook_packet_cycle = cycle
                        self._hook_approach_frames = 0
                        self._hook_last_approach_stamp = -math.inf
                    if patrol['mode'] == 'APPROACH' and stamp > self._hook_last_approach_stamp:
                        self._hook_approach_frames += 1
                        self._hook_last_approach_stamp = stamp
                    patrol['approach_frames'] = self._hook_approach_frames
                    group = mission.selected
                    if group is not None and mission.observer.reason == 'locked':
                        patrol['target_id'] = group['id']
                        members = set(group['members'])
                        related = [g for g in mission.observer.groups.values()
                                   if not g['merged'] and members <= set(g['members'])]
                        observed = related[0] if len(related) == 1 else group
                        patrol['fruit_pixels'] = [
                            item['center'] for item in observed.get('fruit_observations', ())
                        ]
                try:
                    if depth_image is not None:
                        self.hook_observations.publish(image,
                            np.asarray(depth_image, dtype=np.float32)*self.depth_scale,
                            self.color_intrinsics, float(stamp), display_detections,
                            synthetic=self.synthetic, patrol=patrol)
                except Exception as exc:
                    self.get_logger().warning(f'Hook observation side channel failed: {exc}', throttle_duration_sec=5.)
            if self.cut_scene is not None and self.config['cutting']['observation_only']:
                self.last_capture = stamp
                self.diag['reason'] = scene['reason']
                self._draw(image, display_detections, selected, None, None, stamp)
                self.frame_count += 1
                self.rate_samples.append(time.monotonic()-cycle_start)
                return
            self.diag['selected_ripeness'] = None if selected is None else selected.get('ripeness')
            target, depth_m = None, None
            reason = None
            xy_only_hold = False
            if not allow_approach:
                reason = ('mission_motion_inhibited' if getattr(self, 'mission', None) is not None
                          else 'harvest_' + self.harvest_mode.lower())
            elif not self.ready:
                reason = 'arm_not_ready'
            elif age > self.target_cfg['observation_max_age_sec'] or age < -.02:
                reason = 'stale_image'
            elif self.last_capture is not None and stamp <= self.last_capture:
                reason = 'duplicate_image'
            elif pose is None or not self.pose_history or now-self.pose_history[-1][0] > self.actual_max_age:
                reason = 'stale_or_unsynchronized_pose'
            elif selected is None:
                reason = 'target_lost_or_ambiguous'
            elif self.servo.image_approach_enabled and not self.servo.accept_approach_target():
                # This must precede _z_observation: previously a reacquired ID
                # could start Z motion before update_approach rejected its ID.
                reason = self.servo.approach_fault
                self.diag.update(track_id=self.servo.track_id,
                    locked_track_id=self.servo.approach_track_id,
                    center=list(map(float, selected['center'])),
                    pixel_error=(np.asarray(selected['center'])-self.servo.pixel).tolist(),
                    approach_mode=self.servo.approach_mode)
            else:
                u, v = selected['center']
                depth_m = (selected.get('depth_m') if getattr(self, 'mission', None) is not None else
                           self._depth_at(depth_image, u, v, selected['mask']) if depth_image is not None else None)
                if self.servo.image_approach_enabled:
                    self.servo.note_approach_depth(depth_m)
                self.diag.update(track_id=self.servo.track_id, center_source=selected['center_source'],
                                 confidence=selected['confidence'], bbox=list(selected['box']),
                                 center=[float(u), float(v)],
                                 pixel_error=(np.array([u, v])-self.servo.pixel).tolist(),
                                 pixel_error_u_px=float(u-self.servo.pixel[0]), depth_m=depth_m)
                z_holds_xy = False
                if getattr(self, 'z_enabled', False):
                    # Z uses the 2-D detection independently of depth validity.
                    reason, z_holds_xy = self._z_observation((u, v), pose, stamp, image.shape[0])
                if reason is None and not z_holds_xy:
                    ray = rs.rs2_deproject_pixel_to_point(self.color_intrinsics, [float(self.servo.pixel[0]), float(v)], 1.)
                    if self.servo.image_approach_enabled:
                        observed_ray = rs.rs2_deproject_pixel_to_point(self.color_intrinsics, [float(u), float(v)], 1.)
                        target, details = self.servo.update_approach((u, v), observed_ray, ray, pose, stamp, depth_m)
                        self.diag.update(details)
                        if target is None:
                            reason = details['reason']
                            xy_only_hold = getattr(self, 'z_enabled', False)
                    elif depth_m is None:
                        reason = 'invalid_mask_depth'
                        xy_only_hold = getattr(self, 'z_enabled', False)
                    else:
                        point = rs.rs2_deproject_pixel_to_point(self.color_intrinsics, [float(u), float(v)], depth_m)
                        target, details = self.servo.update((u, v), point, ray, pose, stamp)
                        self.diag.update(details)
                        if target is None:
                            reason = details['reason']
                            xy_only_hold = getattr(self, 'z_enabled', False)
                    self.diag['vertical_controlled'] = getattr(self, 'z_enabled', False)
                    mode = self.diag.get('approach_mode')
                    if mode is not None and mode != getattr(self, 'last_logged_approach_mode', None):
                        self.last_logged_approach_mode = mode
                        self.get_logger().info(
                            f"XY approach mode={mode} depth_m={depth_m} "
                            f"confirmed={self.servo.depth_control_ready} blind_travel_m={self.servo.blind_travel:.3f}")
            self.last_capture = stamp
            if getattr(self, 'y_stage_enabled', False):
                mission_mode=getattr(self,'mission',None) is not None
                self.diag.update(coordinate_frame=self.frame_id,
                    cluster_center_source='image_group_centroid' if mission_mode else 'tracked_tomato',
                    axis_allocation={'X':'arm','Y':'stage','Z':'lift'})
                if selected is not None and pose is not None and depth_m is not None:
                    optical = np.asarray(rs.rs2_deproject_pixel_to_point(
                        self.color_intrinsics, list(map(float, selected['center'])), float(depth_m)))
                    z_sample = min(list(self.pose_z_history), key=lambda p: abs(p[0]-stamp)) if self.pose_z_history else None
                    if z_sample is not None:
                        origin = np.r_[pose[:2], z_sample[1]] + rotation(pose[2]-self.servo.reference) @ self.camera_to_ee[:3,3]
                        point=(origin+self.servo.camera_rotation(pose[2])@optical).tolist()
                        if mission_mode:
                            self.diag['group_ray_surface_depth_point_tracking_m']=point
                            self.diag['group_3d_center_verified']=False
                        else:
                            self.diag['cluster_center_world_m']=point
            if reason:
                self._hold(reason, xy_only=xy_only_hold)
            elif target is not None:
                self._publish_goal(target)
                self.diag['goal_pose'] = target.tolist()
            self._draw(image, display_detections, selected, target, depth_m, stamp)
            self.frame_count += 1
            self.rate_samples.append(time.monotonic()-cycle_start)
        except Exception as exc:
            exception_traceback = traceback.format_exc()
            self._hold('camera_or_inference_error')
            self.diag['detail'] = str(exc)
            if time.monotonic()-self.last_cycle_error_log >= 5.:
                frame = locals().get('image')
                depth_frame = locals().get('depth_image')
                context = dict(
                    exception_type=type(exc).__name__,
                    exception=str(exc),
                    frame_shape=None if frame is None else list(frame.shape),
                    depth_shape=None if depth_frame is None else list(depth_frame.shape),
                    diagnostics=self.diag,
                )
                self.get_logger().error(
                    'Vision frame processing failed; all-axis hold requested.\n'
                    + exception_traceback
                    + '\ncycle_context=' + json.dumps(context, default=str))
                self.last_cycle_error_log = time.monotonic()
            self._show_status(str(exc)[:160])
        else:
            try:
                self._record_camera_direction(pose, stamp, target if reason is None else None)
            except Exception as exc:
                self.get_logger().warning(f'XY direction diagnostics failed: {exc}',
                                          throttle_duration_sec=5.)
        finally:
            self.diag.update(processing_sec=time.monotonic()-cycle_start,
                             stamp=self.get_clock().now().nanoseconds/1e9,
                             camera_frame_age_sec=max(0., time.monotonic()-self.last_frame_time),
                             camera_reconnect_count=getattr(self, 'camera_reconnect_count', 0),
                             segmentation_display=self.show_segmentation)
            if getattr(self, 'mission', None) is not None and not scout_active:
                self.mission.finish(getattr(self, 'capture_stamp', 0.))
            try:
                self.diag_pub.publish(String(data=json.dumps(self.diag, allow_nan=False)))
            except _rclpy.RCLError:
                if rclpy.ok():
                    raise
            if time.monotonic()-self.last_rate_log >= 5.:
                elapsed = time.monotonic()-self.last_rate_log
                average_ms = 1000*float(np.mean(self.rate_samples)) if self.rate_samples else 0.
                self.get_logger().info(f"vision rate={len(self.rate_samples)/elapsed:.2f}fps "
                    f"cycle_avg={average_ms:.1f}ms reason={self.diag['reason']} "
                    f"frame_age={self.diag['camera_frame_age_sec']:.1f}s")
                self.last_rate_log = time.monotonic()
                self.rate_samples.clear()

    def _show_status(self, message):
        image = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        cv2.putText(image, f"{getattr(self, 'camera_label', 'D405')} REALTIME VIEW", (18, 38), cv2.FONT_HERSHEY_SIMPLEX,
                    .8, (255, 255, 255), 2)
        lines = [message[i:i + 58] for i in range(0, len(message), 58)] or [""]
        for index, line in enumerate(lines[:5]):
            cv2.putText(image, line, (18, 90 + index * 34), cv2.FONT_HERSHEY_SIMPLEX,
                        .55, (0, 220, 255), 1)
        self._show_window(image)

    def _show_window(self, image):
        if not self.show_window and not self.record_video:
            return
        # A mutually-exclusive ROS callback group prevents overlap, but a
        # thread pool can still move successive callbacks between workers.
        # Qt-backed HighGUI requires a stable GUI thread, including cleanup.
        if threading.current_thread() is not threading.main_thread():
            raise RuntimeError("OpenCV GUI must run on the main thread; use SingleThreadedExecutor")
        if self.show_window and not self.window_created:
            cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
            if self.cut_scene is not None:
                cv2.setMouseCallback(self.window_name, self._cut_mouse)
            self.window_created = True
        if self.cut_scene is not None:
            self.cut_scene.draw(image)
        if getattr(self,'mission',None) is not None:
            self.mission.draw(image)
        if self.record_video:
            self._write_video_frame(image)
        if not self.show_window:
            return
        cv2.imshow(self.window_name, image)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord('q'), 27):
            rclpy.shutdown()
        elif getattr(self,'mission',None) is not None and key in (
                ord('s'),ord('S'),ord('c'),ord('C'),ord('r'),ord('R'),ord('h'),ord('H'),ord('b'),ord('B'),ord(' ')):
            self.mission.key_pub.publish(String(data=chr(key).lower()))
        elif (self.cut_scene is not None and not self.config['cutting']['observation_only']
              and key in (ord(' '), ord('c'), ord('C'))):
            self.cut_control_pub.publish(String(data=chr(key).lower()))
        elif key in (ord('m'), ord('M')):
            self.show_segmentation = not self.show_segmentation
            self.get_logger().info(f'Segmentation display: {"ON" if self.show_segmentation else "OFF"}')

    def _cut_mouse(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and self.cut_scene.lock.track is None:
            self.cut_scene.lock.click = (x, y)

    def _cut_select_callback(self, msg):
        try:
            data = json.loads(msg.data)
            if data == 'reset' and self.harvest_mode in ('HARVEST_HOLD', 'RETURNED', 'APPROACH', 'DISABLED'):
                self.cut_reset_requested = True
            elif isinstance(data, list) and len(data) == 2 and all(math.isfinite(float(v)) for v in data):
                if self.cut_scene.lock.track is None:
                    self.cut_scene.lock.click = tuple(data)
        except (ValueError, TypeError):
            pass

    def _cut_ee_callback(self, msg):
        try:
            data = json.loads(msg.data)
            age = self.get_clock().now().nanoseconds/1e9-float(data['stamp'])
            sensor_age = data.get('sensor_age_sec')
            if (sensor_age is not None and 0 <= age and 0 <= sensor_age
                    and age+sensor_age <= self.config['cutting']['perception']['ee_feedback_max_age_sec']):
                self.cut_ee = (data['sensor'], time.monotonic()-age-sensor_age)
        except (ValueError, TypeError, KeyError):
            pass

    def _cut_intent_callback(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                self.cut_scene.intent = data
        except (ValueError, TypeError):
            pass

    @staticmethod
    def _class_color(class_name):
        return {'tomato': (0, 0, 255), 'peduncle': (0, 200, 255),
                'main-stem': (0, 200, 0)}.get(class_name.lower(), (255, 180, 0))

    def _draw_detection_masks(self, image, detections):
        if self.show_segmentation:
            for det in detections:
                mask = det.get('mask')
                if mask is None:
                    continue
                color = self._class_color(det.get('class_name', 'tomato'))
                image[mask] = ((1.-self.mask_alpha)*image[mask] +
                               self.mask_alpha*np.asarray(color)).astype(np.uint8)
                contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL,
                                               cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(image, contours, -1, color, 1)
        self._draw_calyx_exclusions(image)

    def _draw_calyx_exclusions(self, image):
        contours = getattr(self, 'calyx_contours', ())
        if contours:
            cv2.drawContours(image, contours, -1, (255, 200, 0), 1)

    def _draw_detection_labels(self, image, detections, selected=None):
        for det in detections:
            x1, y1, x2, y2 = [int(round(value)) for value in det["box"]]
            u, v = [int(round(v)) for v in det["center"]]
            chosen = det is selected
            name = det.get('class_name', 'tomato')
            color = self._class_color(name)
            cv2.rectangle(image, (x1, y1), (x2, y2), color, 2 if chosen else 1)
            cv2.circle(image, (u, v), 5, color, -1)
            if chosen:
                cv2.circle(image, (u, v), 8, (255, 255, 255), 2)
            fruit_label='' if 'fruit_id' not in det else f" F{det['fruit_id']}"
            cv2.putText(image, f"{name}{fruit_label} {det['confidence']:.2f}", (x1, max(20, y1-6)),
                        cv2.FONT_HERSHEY_SIMPLEX, .55, color, 2)
            ripe = det.get('ripeness')
            if ripe is not None:
                score = ripe['score']
                shown = '--' if score is None else f'{score*100:.1f}%'
                label = f"R={shown} {ripe['status']}"
                if score is None and ripe['status'] != 'DISABLED':
                    label += ' '+ripe['reason']
                label_color = {'RIPE': (100, 255, 100), 'UNRIPE': (100, 200, 255),
                               'UNCERTAIN': (0, 255, 255)}.get(ripe['status'], (210, 210, 210))
                (tw, th), base = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .45, 1)
                tx = max(0, min(x1, image.shape[1]-tw-4))
                ty = min(image.shape[0]-base-2, max(th+2, y2+th+4))
                cv2.rectangle(image, (tx, ty-th-2), (tx+tw+3, ty+base+1), (0, 0, 0), -1)
                cv2.putText(image, label, (tx+1, ty), cv2.FONT_HERSHEY_SIMPLEX, .45, label_color, 1)

    def _draw(self, image, detections, selected, target, depth_m, capture_stamp=None):
        if getattr(self,'mission',None) is not None:
            roi=selection_roi_ratio(self.mission.cfg['selection'], 'd405')
            h,w=image.shape[:2]
            cv2.rectangle(image,(round(roi[0]*w),round(roi[1]*h)),
                (round(roi[2]*w),round(roi[3]*h)),(200,120,0),1)
            for group in self.mission.observer.groups.values():
                box=list(map(round,group['box']))
                cv2.rectangle(image,tuple(box[:2]),tuple(box[2:]),(255,255,0),1)
                cv2.putText(image,f"Group {group['id']} fruits={group['members']} {group['grouping']}",
                    (box[0],min(h-4,box[3]+16)),cv2.FONT_HERSHEY_SIMPLEX,.4,(255,255,0),1)
            if self.mission.selected is not None:
                cv2.circle(image,tuple(map(round,self.mission.selected['center'])),10,(255,255,255),2)
        self._draw_detection_masks(image, detections)
        center = tuple(np.rint(self.servo.pixel).astype(int))
        cv2.drawMarker(image, center, (255, 255, 0), cv2.MARKER_CROSS, 24, 2)
        if getattr(self, 'z_enabled', False):
            for key, color in (('z_trigger_px', (0, 180, 255)), ('z_stop_px', (0, 200, 0))):
                band = self.diag.get(key)
                if band is not None:
                    for sign in (-1, 1):
                        y = round(self.servo.pixel[1]+sign*band)
                        if 0 <= y < image.shape[0]:
                            cv2.line(image, (0, y), (image.shape[1]-1, y), color, 1)
        self._draw_detection_labels(image, detections, selected)
        text = [f"ID={self.servo.track_id} {self.diag.get('center_source', '-')} {self.diag.get('reason')}",
                f"pixel error={self.diag.get('pixel_error', '-')} Zerror={self.diag.get('vertical_error_px', '-')}px",
                f"{self.servo.approach_mode if self.servo.image_approach_enabled else 'DEPTH'} depth={depth_m} desired={self.servo.distance}",
                f"target pixel={tuple(self.servo.pixel)} yaw={math.degrees(self.servo.yaw):.1f} deg",
                f"Masks {'ON' if self.show_segmentation else 'OFF'} [M] | tomato=red peduncLe=yellow main-stem=green",
                f"R=red fraction | ripe >= {(self.ripeness.threshold+self.ripeness.margin)*100:.0f}% "
                f"unripe < {(self.ripeness.threshold-self.ripeness.margin)*100:.0f}% | display only"]
        for i, line in enumerate(text):
            cv2.putText(image, line, (10, 25+25*i), cv2.FONT_HERSHEY_SIMPLEX, .45, (255,255,255), 1)
        if self._draw_grab_tool_points(image, capture_stamp):
            cv2.putText(image, "Purple: EE fingertip obstacle samples",
                        (10, image.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX,
                        .42, (255, 0, 255), 1)
        # Show exactly one fully annotated image per successful cycle. A raw
        # preview here and another imshow after inference causes flickering.
        self._show_window(image)

    def grab_tool_points_callback(self, msg):
        try:
            payload = json.loads(msg.data)
            stamp = float(payload["stamp"])
            points = payload["points"]
            if not math.isfinite(stamp) or not isinstance(points, list):
                return
            parsed = []
            for point in points:
                if (not isinstance(point, list) or len(point) != 2
                        or not all(math.isfinite(float(value)) for value in point)):
                    return
                parsed.append((int(round(float(point[0]))), int(round(float(point[1])))))
            self.grab_tool_points = (stamp, parsed)
            self.grab_tool_points_received = time.monotonic()
        except (ValueError, KeyError, TypeError, OverflowError):
            return

    def _draw_grab_tool_points(self, image, capture_stamp):
        sample = self.grab_tool_points
        if (sample is None or not sample[1]
                or time.monotonic() - self.grab_tool_points_received > 0.25
                or capture_stamp is None
                or abs(float(capture_stamp) - sample[0]) > 0.25):
            return False
        h, w = image.shape[:2]
        for u, v in sample[1]:
            if 0 <= u < w and 0 <= v < h:
                cv2.circle(image, (u, v), 2, (255, 0, 255), -1)
        return True

    def _write_video_frame(self, image):
        now = time.monotonic()
        if self.video_writer is None:
            from datetime import datetime
            from pathlib import Path

            path = Path(self.video_output).expanduser() if self.video_output else (
                Path.cwd() / "records" / ("camera_view_%s.mp4" % datetime.now().strftime("%Y%m%d_%H%M%S"))
            )
            path.parent.mkdir(parents=True, exist_ok=True)
            self.video_output = str(path.resolve())
            self.video_writer = cv2.VideoWriter(
                self.video_output, cv2.VideoWriter_fourcc(*"mp4v"),
                self.video_fps, (int(image.shape[1]), int(image.shape[0])),
            )
            if not self.video_writer.isOpened():
                self.get_logger().error("MP4 recorder could not open: " + self.video_output)
                self.video_writer.release()
                self.video_writer = None
                self.record_video = False
                return
            self.get_logger().info(
                f"Camera view recording started: {self.video_output} at {self.video_fps:g} fps"
            )
            self.video_started_at = now
        self._fill_video_until(now)
        slot = int((now - self.video_started_at) * self.video_fps)
        if self.video_frame_count == slot:
            self.video_writer.write(image)
            self.video_frame_count += 1
        self.video_last_frame = image.copy()

    def _fill_video_until(self, now):
        # The MP4 uses fixed FPS, while displayed frames arrive at different
        # rates during inference, mode changes and camera stalls.
        until = int((now - self.video_started_at) * self.video_fps)
        while self.video_last_frame is not None and self.video_frame_count < until:
            self.video_writer.write(self.video_last_frame)
            self.video_frame_count += 1

    def destroy_node(self):
        try:
            if getattr(self,'mission',None) is not None:
                self.mission.stop_scout_camera()
            self._stop_camera()
        finally:
            if self.video_writer is not None:
                self._fill_video_until(time.monotonic())
                self.video_writer.release()
                self.get_logger().info(
                    f"Camera view recording saved: {self.video_output}; "
                    f"frames={self.video_frame_count}, duration={self.video_frame_count / self.video_fps:.2f}s"
                )
                self.video_writer = None
            if self.window_created:
                cv2.destroyAllWindows()
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = None
    try:
        node = RealtimeTomatoDetector()
        # Only ROS subscriptions run on the worker. HighGUI, SDK and inference
        # remain on main, including shutdown, avoiding Qt cross-thread hangs.
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        def receive():
            try:
                executor.spin()
            except ExternalShutdownException:
                pass
            except _rclpy.RCLError:
                if rclpy.ok():
                    raise
        worker = threading.Thread(target=receive, daemon=True)
        worker.start()
        deadline = time.monotonic()
        while rclpy.ok():
            node.process_frame()
            deadline += 1./node.rate_hz
            time.sleep(max(0., deadline-time.monotonic()))
            if time.monotonic()-deadline > 1./node.rate_hz:
                deadline = time.monotonic()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except _rclpy.RCLError:
        if rclpy.ok():
            raise
    finally:
        # Stop subscriptions before destroying node; GUI cleanup remains on main.
        if executor is not None:
            executor.shutdown(timeout_sec=2.0)
            if "worker" in locals():
                worker.join(timeout=2.)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
