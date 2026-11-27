"""Validate motion geometry before hardware nodes are launched."""

from pathlib import Path
import math
import numpy as np
import yaml


def load(path):
    path = Path(path)
    cfg = yaml.safe_load(path.read_text())
    cfg.setdefault("moving_opening_extra_m", 0.005)
    cfg.setdefault("maximum_fruit_shift_m", 0.050)
    cfg.setdefault("replan_target_gate_m", 0.020)
    cfg.setdefault("maximum_entry_replans", 2)
    cfg.setdefault("grasp_no_contact_retries", 1)
    cfg.setdefault("grasp_retry_lift_m", 0.005)
    cfg.setdefault("retreat_distance_m", 0.200)
    cfg.setdefault("retreat_initial_pull_m", 0.050)
    cfg.setdefault("retreat_timeout_sec", 360.0)
    if type(cfg.get("require_ripe",True)) is not bool:raise ValueError("require_ripe must be boolean")
    for key in (
        "calibration_valid",
        "release_calibration_valid",
        "result_unknown_retry",
    ):
        if type(cfg[key]) is not bool:
            raise ValueError(key + " must be boolean")
    for key in (
        "maximum_observation_age_sec",
        "capture_stable_sec",
        "camera_height_m",
        "finger_thickness_m",
        "finger_length_m",
        "grasp_depth_m",
        "opening_margin_m",
        "minimum_diameter_m",
        "maximum_diameter_m",
        "maximum_sphere_fit_error_m",
        "position_uncertainty_m",
        "clearance_margin_m",
        "waypoint_step_m",
        "maximum_entry_m",
        "maximum_diameter_change_m",
        "maximum_correction_m",
        "moving_opening_extra_m",
        "maximum_fruit_shift_m",
        "replan_target_gate_m",
        "settling_sec",
        "retreat_distance_m",
        "retreat_initial_pull_m",
        "retreat_timeout_sec",
        "grasp_retry_lift_m",
    ):
        if not math.isfinite(float(cfg[key])) or cfg[key] <= 0:
            raise ValueError("invalid " + key)
    if (type(cfg["grasp_no_contact_retries"]) is not int
            or not 0 <= cfg["grasp_no_contact_retries"] <= 3):
        raise ValueError("grasp_no_contact_retries must be an integer in [0, 3]")
    if cfg["maximum_fruit_shift_m"] < cfg["maximum_correction_m"]:
        raise ValueError("maximum_fruit_shift_m must cover maximum_correction_m")
    if (type(cfg["maximum_entry_replans"]) is not int
            or cfg["maximum_entry_replans"] < 0):
        raise ValueError("maximum_entry_replans must be a non-negative integer")
    cfg["grasp_z_offset_m"] = float(cfg.get("grasp_z_offset_m", 0.0))
    if not math.isfinite(cfg["grasp_z_offset_m"]):
        raise ValueError("invalid grasp_z_offset_m")
    if not 0 < cfg["minimum_diameter_m"] < cfg["maximum_diameter_m"] <= 0.1:
        raise ValueError("invalid fruit diameter range")
    if not 0 <= cfg["cushion_thickness_m"] <= 0.015:
        raise ValueError("invalid cushion thickness")
    if not 0 < cfg["minimum_valid_depth_fraction"] <= 1:
        raise ValueError("invalid depth support fraction")
    if not 85 <= cfg["release_motor_deg"] <= 275:
        raise ValueError("ID05 release outside motor range")
    if not -45 <= cfg["camera_pitch_down_deg"] <= 45:
        raise ValueError("unsupported camera pitch")
    for degrees in cfg["roll_candidates_deg"]:
        if not math.isfinite(degrees) or not 90 <= degrees <= 270:
            raise ValueError("invalid roll candidate")
    vector = np.array(cfg["j3_to_horn_m"], float)
    if vector.shape != (3,) or not np.isfinite(vector).all():
        raise ValueError("invalid J3 transform")
    for limits in cfg["body_boxes_m"]:
        box = np.asarray(limits, float)
        if (
            box.shape != (2, 3)
            or not np.isfinite(box).all()
            or np.any(box[0] >= box[1])
        ):
            raise ValueError("invalid CAD body box")
    mesh = (path.parent / cfg["finger_mesh"]).resolve()
    if not mesh.is_file():
        for parent in path.parents:
            candidate = parent / "3dmodels/finger_B_slim.stl"
            if candidate.is_file():
                mesh = candidate
                break
    if not mesh.is_file():
        raise FileNotFoundError("finger_B_slim.stl is required")
    return cfg, mesh
