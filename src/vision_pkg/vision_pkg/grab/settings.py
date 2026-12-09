"""Validate motion geometry before hardware nodes are launched."""

from pathlib import Path
import math
import numpy as np
import yaml
from .front_truss import DEFAULTS as FRONT_TRUSS_DEFAULTS


FRUIT_SELECTION_DEFAULTS = {
    "maximum_comparisons": 3,
    "fast_clearance_m": 0.003,
    "fast_joint_margin_deg": 3.0,
    "preferred_clearance_m": 0.025,
    "clearance_weight": 3.0,
    "obstacle_voxel_cost_m": 0.00015,
    "obstacle_neighbourhood_m": 0.025,
}


def load(path):
    path = Path(path)
    cfg = yaml.safe_load(path.read_text())
    red = cfg.get("ripe_surface_hsv")
    if red is not None:
        bounds = {"hue_low_max": (0, 178), "hue_high_min": (1, 179),
                  "min_saturation": (1, 255), "min_value": (1, 255)}
        if (not isinstance(red, dict)
                or any(type(red.get(k)) is not int or not low <= red[k] <= high
                       for k, (low, high) in bounds.items())
                or red["hue_low_max"] >= red["hue_high_min"]):
            raise ValueError("invalid ripe_surface_hsv thresholds")
    cfg.setdefault("entry_replan_shift_m", 0.005)
    depth_filter_sd = cfg.setdefault("entry_replan_depth_filter_sd_m", 0.0)
    if (type(depth_filter_sd) not in (int, float)
            or not math.isfinite(depth_filter_sd) or depth_filter_sd < 0):
        raise ValueError("entry_replan_depth_filter_sd_m must be finite and non-negative")
    cfg.setdefault("entry_replan_z_tolerance_m", 0.010)
    cfg.setdefault("entry_partial_surface_enabled", False)
    cfg.setdefault("entry_unmasked_surface_enabled", False)
    cfg["entry_tip_contact_allowance_m"] = float(cfg.get("entry_tip_contact_allowance_m", 0.0))
    maximum_age = float(cfg["maximum_observation_age_sec"])
    cfg["entry_sweep_max_age_sec"] = float(cfg.get("entry_sweep_max_age_sec", maximum_age))
    if not 0 <= cfg["entry_tip_contact_allowance_m"] <= 0.002:
        raise ValueError("entry_tip_contact_allowance_m must be between 0 and 2 mm")
    cfg["clearance_margin_m"] = float(cfg["clearance_margin_m"])
    if not math.isfinite(cfg["clearance_margin_m"]) or cfg["clearance_margin_m"] < 0:
        raise ValueError("clearance_margin_m must be finite and non-negative")
    if not maximum_age <= cfg["entry_sweep_max_age_sec"] <= max(2.0, maximum_age):
        raise ValueError("entry_sweep_max_age_sec must be at least the observation age and at most 2 sec")
    cfg.setdefault("entry_obstacle_max_age_sec", 3.0)
    cfg["grasp_stem_max_age_sec"] = float(cfg.get("grasp_stem_max_age_sec", 10.0))
    cfg["grasp_stem_margin_m"] = float(cfg.get("grasp_stem_margin_m", 0.005))
    if not 0 < cfg["grasp_stem_max_age_sec"] <= 15:
        raise ValueError("grasp_stem_max_age_sec must be within (0, 15] sec")
    if not 0 < cfg["grasp_stem_margin_m"] <= 0.015:
        raise ValueError("grasp_stem_margin_m must be within (0, 0.015] m")
    cfg.setdefault("entry_continue_after_segment", 6)
    cfg.setdefault("replan_target_gate_m", 0.020)
    cfg.setdefault("maximum_entry_replans", 2)
    cfg["entry_grasp_after_pause_max_age_sec"] = float(cfg.get("entry_grasp_after_pause_max_age_sec", 0.0))
    cfg["deferred_fruit_gate_m"] = float(cfg.get("deferred_fruit_gate_m", 0.020))
    if not 0.0 <= cfg["entry_grasp_after_pause_max_age_sec"] <= 3.0:
        raise ValueError("entry_grasp_after_pause_max_age_sec must be between 0 and 3 sec")
    cfg["entry_grasp_z_correction_max_m"] = float(cfg.get("entry_grasp_z_correction_max_m", 0.0))
    if not 0.0 <= cfg["entry_grasp_z_correction_max_m"] <= 0.020:
        raise ValueError("entry_grasp_z_correction_max_m must be between 0 and 20 mm")
    max_forward_error = cfg.get("entry_grasp_max_forward_error_m")
    if max_forward_error is not None:
        max_forward_error = float(max_forward_error)
        if not 0.0 <= max_forward_error <= 0.020:
            raise ValueError("entry_grasp_max_forward_error_m must be between 0 and 20 mm")
        cfg["entry_grasp_max_forward_error_m"] = max_forward_error
    if not 0.0 < cfg["deferred_fruit_gate_m"] <= 0.04:
        raise ValueError("deferred_fruit_gate_m must be within (0, 0.04] m")
    cfg.setdefault("grasp_no_contact_retries", 4)
    cfg.setdefault("release_overall_yaw_deg", 90.0)
    cfg.setdefault("maximum_entries_per_truss", 10)
    cfg.setdefault("no_ripe_confirm_frames", 3)
    cfg.setdefault("entry_target_association_gate_m", 0.080)
    cfg.setdefault("entry_target_association_ambiguity_m", 0.006)
    cfg.setdefault("entry_require_mask_and_3d", False)
    cfg.setdefault("entry_strict_association_gate_m", 0.035)
    cfg.setdefault("entry_surface_gate_m", 0.008)
    cfg.setdefault("entry_geometry_refresh_sec", 0.3)
    cfg.setdefault("entry_reobserve_timeout_sec", 3.0)
    cfg.setdefault("reobserve_on_fruit_shape_error", False)
    cfg.setdefault("entry_confirmed_loss_sec", 1.0)
    cfg.setdefault("parallel_entry_staging_m", 0.0)
    if not 0.0 <= float(cfg["parallel_entry_staging_m"]) <= 0.040:
        raise ValueError("parallel_entry_staging_m must be between 0 and 0.04 m")
    cfg.setdefault("target_visibility_depth_gate_m", 0.080)
    cfg.setdefault("grasp_retry_step_m", 0.010)
    cfg.setdefault("retry_near_truss_m", 0.050)
    cfg.setdefault("retreat_distance_m", 0.050)
    cfg.setdefault("grasp_twist_deg", 0.0)
    cfg.setdefault("grasp_calyx_lift_m", 0.0)
    cfg["grasp_calyx_lift_m"] = float(cfg["grasp_calyx_lift_m"])
    if not 0.0 <= cfg["grasp_calyx_lift_m"] <= 0.020:
        raise ValueError("grasp_calyx_lift_m must be between 0 and 0.020 m")
    cfg.setdefault("grasp_twist_before_pull_deg", 10.0)
    cfg["grasp_twist_deg"] = float(cfg["grasp_twist_deg"])
    twist_lead = cfg["grasp_twist_before_pull_deg"]
    if twist_lead is not None:
        twist_lead = cfg["grasp_twist_before_pull_deg"] = float(twist_lead)
    if (not -180.0 <= cfg["grasp_twist_deg"] <= 180.0
            or twist_lead is not None and not 0.0 <= twist_lead <= 180.0):
        raise ValueError("invalid grasp twist angles")
    cfg.setdefault("retreat_q1_distance_m", 0.100)
    cfg.setdefault("retreat_initial_pull_m", 0.050)
    cfg.setdefault("retreat_timeout_sec", 360.0)
    front = cfg.get("front_truss", {})
    if not isinstance(front, dict):
        raise ValueError("front_truss must be a mapping")
    front = cfg["front_truss"] = {**FRONT_TRUSS_DEFAULTS, **front}
    if type(front["enabled"]) is not bool:
        raise ValueError("front_truss.enabled must be boolean")
    for key in FRONT_TRUSS_DEFAULTS.keys() - {"enabled"}:
        value = front[key]
        if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
            raise ValueError("invalid front_truss." + key)
    for key in ("minimum_valid_frames", "minimum_support_frames"):
        if type(front[key]) is not int:
            raise ValueError("front_truss." + key + " must be an integer")
    if (any(front[k] > 1.0 for k in ("minimum_valid_fraction", "minimum_support_fraction", "minimum_confidence"))
            or front["minimum_support_frames"] > front["minimum_valid_frames"]
            or front["shallow_view_deg"] >= 45.0 or front["axis_match_angle_deg"] >= 90.0):
        raise ValueError("front_truss thresholds are out of range")
    selection = cfg.get("fruit_selection", {})
    if not isinstance(selection, dict):
        raise ValueError("fruit_selection must be a mapping")
    selection = cfg["fruit_selection"] = {**FRUIT_SELECTION_DEFAULTS, **selection}
    if (type(selection["maximum_comparisons"]) is not int
            or not 2 <= selection["maximum_comparisons"] <= 3):
        raise ValueError("fruit_selection.maximum_comparisons must be 2 or 3")
    for key in FRUIT_SELECTION_DEFAULTS.keys() - {"maximum_comparisons"}:
        value = selection[key]
        if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
            raise ValueError("invalid fruit_selection." + key)
    # Right finger closes by increasing ID03; left finger closes by decreasing ID04.
    cfg.setdefault("grasp_close_degrees", [190.0, 170.0])
    if type(cfg.get("require_ripe",True)) is not bool:raise ValueError("require_ripe must be boolean")
    for key in (
        "calibration_valid",
        "release_calibration_valid",
        "result_unknown_retry",
        "entry_require_mask_and_3d",
        "entry_partial_surface_enabled",
        "entry_unmasked_surface_enabled",
        "reobserve_on_fruit_shape_error",
    ):
        if type(cfg[key]) is not bool:
            raise ValueError(key + " must be boolean")
    for key in (
        "maximum_observation_age_sec",
        "capture_stable_sec",
        "finger_thickness_m",
        "finger_length_m",
        "grasp_depth_m",
        "opening_margin_m",
        "minimum_diameter_m",
        "maximum_diameter_m",
        "maximum_sphere_fit_error_m",
        "position_uncertainty_m",
        "waypoint_step_m",
        "maximum_entry_m",
        "maximum_diameter_change_m",
        "entry_replan_shift_m",
        "entry_replan_z_tolerance_m",
        "entry_obstacle_max_age_sec",
        "replan_target_gate_m",
        "settling_sec",
        "retreat_distance_m",
        "retreat_q1_distance_m",
        "retreat_initial_pull_m",
        "retreat_timeout_sec",
        "grasp_retry_step_m",
        "retry_near_truss_m",
        "entry_target_association_gate_m",
        "entry_target_association_ambiguity_m",
        "entry_strict_association_gate_m",
        "entry_surface_gate_m",
        "entry_geometry_refresh_sec",
        "entry_reobserve_timeout_sec",
        "entry_confirmed_loss_sec",
        "target_visibility_depth_gate_m",
    ):
        if not math.isfinite(float(cfg[key])) or cfg[key] <= 0:
            raise ValueError("invalid " + key)
    if (type(cfg["grasp_no_contact_retries"]) is not int
            or not 0 <= cfg["grasp_no_contact_retries"] <= 8):
        raise ValueError("grasp_no_contact_retries must be an integer in [0, 8]")
    if type(cfg["maximum_entries_per_truss"]) is not int or cfg["maximum_entries_per_truss"] < 1:
        raise ValueError("maximum_entries_per_truss must be a positive integer")
    if type(cfg["no_ripe_confirm_frames"]) is not int or cfg["no_ripe_confirm_frames"] < 2:
        raise ValueError("no_ripe_confirm_frames must be an integer >=2")
    if (type(cfg["maximum_entry_replans"]) is not int
            or cfg["maximum_entry_replans"] < 0):
        raise ValueError("maximum_entry_replans must be a non-negative integer")
    if (type(cfg["entry_continue_after_segment"]) is not int
            or cfg["entry_continue_after_segment"] < 1):
        raise ValueError("entry_continue_after_segment must be a positive integer")
    cfg["grasp_z_offset_m"] = float(cfg.get("grasp_z_offset_m", 0.0))
    if not math.isfinite(cfg["grasp_z_offset_m"]):
        raise ValueError("invalid grasp_z_offset_m")
    cfg["grasp_lateral_offset_m"] = float(cfg.get("grasp_lateral_offset_m", 0.0))
    if not -0.015 <= cfg["grasp_lateral_offset_m"] <= 0.015:
        raise ValueError("grasp_lateral_offset_m must be within ±15 mm")
    if not 0 < cfg["minimum_diameter_m"] < cfg["maximum_diameter_m"] <= 0.1:
        raise ValueError("invalid fruit diameter range")
    if not 0 <= cfg["cushion_thickness_m"] <= 0.015:
        raise ValueError("invalid cushion thickness")
    if not 0 < cfg["minimum_valid_depth_fraction"] <= 1:
        raise ValueError("invalid depth support fraction")
    cfg["release_overall_yaw_deg"] = float(cfg["release_overall_yaw_deg"])
    if not math.isfinite(cfg["release_overall_yaw_deg"]):
        raise ValueError("release_overall_yaw_deg must be finite")
    if not -45 <= cfg["camera_pitch_down_deg"] <= 45:
        raise ValueError("unsupported camera pitch")
    for degrees in cfg["roll_candidates_deg"]:
        if not math.isfinite(degrees) or not 90 <= degrees <= 270:
            raise ValueError("invalid roll candidate")
    cfg["camera_height_m"] = float(cfg["camera_height_m"])
    if not math.isfinite(cfg["camera_height_m"]) or abs(cfg["camera_height_m"]) > 0.5:
        raise ValueError("camera_height_m must be a finite signed offset within 0.5m")
    cfg.setdefault("finger_tip_gap_straight_m", 0.028)
    cfg.setdefault("finger_tip_box_m", [0.001, 0.003, 0.001])
    if not 0 < float(cfg["finger_tip_gap_straight_m"]) < .1:
        raise ValueError("invalid straight finger tip gap")
    close_degrees = np.asarray(cfg["grasp_close_degrees"], dtype=float)
    if close_degrees.shape != (2,) or not np.isfinite(close_degrees).all():
        raise ValueError("grasp_close_degrees must contain finite ID03/ID04 angles")
    if np.any(close_degrees < 0.0) or np.any(close_degrees > 360.0):
        raise ValueError("grasp_close_degrees must be servo angles in [0, 360]")
    cfg["grasp_close_degrees"] = close_degrees.tolist()
    tip_box = np.asarray(cfg["finger_tip_box_m"], dtype=float)
    if tip_box.shape != (3,) or not np.isfinite(tip_box).all() or np.any(tip_box <= 0):
        raise ValueError("finger_tip_box_m must contain three positive dimensions")
    cfg["finger_tip_box_m"] = tip_box.tolist()
    half_spacing = float(cfg["horn_half_spacing_m"])
    if not math.isfinite(half_spacing) or half_spacing <= 0:
        raise ValueError("horn_half_spacing_m must be finite and positive")
    lateral_offset = float(cfg.get("finger_tip_lateral_offset_m", 0.0))
    if not math.isfinite(lateral_offset) or abs(lateral_offset) >= float(cfg["finger_length_m"]):
        raise ValueError("finger_tip_lateral_offset_m must be finite and smaller in magnitude than finger_length_m")
    cfg["finger_tip_lateral_offset_m"] = lateral_offset
    straight_gap = 2.0 * (half_spacing + lateral_offset) - tip_box[0]
    if straight_gap <= 0.0 or abs(straight_gap - float(cfg["finger_tip_gap_straight_m"])) > 0.001:
        raise ValueError(
            "horn spacing, fingertip lateral offset, straight tip gap, and fingertip width are inconsistent"
        )
    if float(cfg["grasp_depth_m"]) > float(cfg["finger_length_m"]):
        raise ValueError("grasp_depth_m cannot exceed finger_length_m")
    cfg.setdefault("initial_ee_degrees", [180.0, 150.0, 210.0])
    if (len(cfg["initial_ee_degrees"]) != 3
            or not np.isfinite(np.asarray(cfg["initial_ee_degrees"], dtype=float)).all()):
        raise ValueError("initial_ee_degrees must contain three finite angles")
    cfg.setdefault("no_ripe_auto_reset", True)
    if type(cfg["no_ripe_auto_reset"]) is not bool:
        raise ValueError("no_ripe_auto_reset must be boolean")
    cfg.setdefault("view_search_exhausted_auto_return", True)
    if type(cfg["view_search_exhausted_auto_return"]) is not bool:
        raise ValueError("view_search_exhausted_auto_return must be boolean")
    cfg.setdefault("reobserve_angles_deg", [20.0, -20.0])
    for key, default, lo, hi in (
        ("view_stage_max_shift_m", 0.0, 0.0, 0.15),
        ("view_stage_ik_fallback_shift_m", 0.0, 0.0, 0.15),
        ("view_side_deadband_m", 0.006, 0.0, 0.05),
        ("view_stage_step_m", 0.020, 0.010, 0.050),
        ("view_stage_speed_m_s", 0.040, 0.005, 0.15),
    ):
        cfg[key] = float(cfg.get(key, default))
        if not lo <= cfg[key] <= hi:
            raise ValueError(f"{key} outside supported bounds")
    cfg.setdefault("maximum_reobservations", len(cfg["reobserve_angles_deg"]))
    cfg.setdefault("side_view_on_entry_retry", False)
    if type(cfg["side_view_on_entry_retry"]) is not bool:
        raise ValueError("side_view_on_entry_retry must be boolean")
    view_angles = np.asarray(cfg["reobserve_angles_deg"], dtype=float)
    if view_angles.ndim != 1 or not np.isfinite(view_angles).all():
        raise ValueError("reobserve_angles_deg must be a finite angle list")
    if np.any(np.abs(view_angles) > 45.0):
        raise ValueError("reobserve_angles_deg must stay within the 45-degree orbit bound")
    magnitudes = np.abs(view_angles)
    cfg.setdefault("entry_retry_view_angles_deg",
                   view_angles[(magnitudes > 0.0) & (magnitudes <= 40.0)].tolist())
    retry_angles = np.asarray(cfg["entry_retry_view_angles_deg"], dtype=float)
    if (retry_angles.ndim != 1 or not np.isfinite(retry_angles).all()
            or np.any(np.abs(retry_angles) > 40.0) or np.any(retry_angles == 0.0)):
        raise ValueError("entry_retry_view_angles_deg must be a list of nonzero angles within ±40 degrees")
    cfg["entry_retry_view_angles_deg"] = retry_angles.tolist()
    if (type(cfg["maximum_reobservations"]) is not int
            or cfg["maximum_reobservations"] < 0):
        raise ValueError("maximum_reobservations must be a non-negative integer")
    vector = np.array(cfg["j3_to_horn_m"], float)
    if vector.shape != (3,) or not np.isfinite(vector).all():
        raise ValueError("invalid J3 transform")
    # The new fingers are represented by calibrated direct-drive dimensions.
    # A stale STL is deliberately not required for the current geometry model.
    return cfg, None
