"""Two-finger variant of the supervised D405 patrol; simulation is default."""

import math
import tempfile
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def build(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    if value("backend") not in ("sim", "can_mixed"):
        raise ValueError(
            "grab hardware requires can_mixed with U2D2 IDs2..5 shared ownership"
        )
    from vision_pkg.grab.settings import load

    unified_path = Path(value("unified_config")).expanduser()
    unified = yaml.safe_load(unified_path.read_text())
    if (not isinstance(unified, dict)
            or unified.get("config_schema") != "vision_grab_harvest/v1"
            or not all(
        key in unified for key in ("patrol", "tracking", "harvest", "ee")
            ) or not isinstance(unified.get("software_limits"), dict)):
        raise ValueError(
            "unified_config must use vision_grab_harvest/v1 and contain patrol, "
            "tracking, harvest, ee, and software_limits mappings"
        )

    def materialize(section, suffix):
        with tempfile.NamedTemporaryFile(
            "w", suffix=f"_{suffix}.yaml", delete=False
        ) as stream:
            yaml.safe_dump(unified[section], stream, sort_keys=False)
            return stream.name

    mission_source = value("config_file") or materialize("patrol", "grab_patrol")
    tracking_source = value("tracking_config") or materialize("tracking", "grab_tracking")
    harvest_source = value("grab_config") or materialize("harvest", "grab_harvest")
    ee_source = value("grab_ee_config") or materialize("ee", "grab_ee")

    grab_cfg, _ = load(harvest_source)
    mission = yaml.safe_load(Path(mission_source).read_text())
    if value("synthetic_camera").lower() == "true":
        mission["simulation"]["targets_camera_m"] = [
            grab_cfg["simulation_target_camera_m"]
        ]
    mission.setdefault("scout_camera", {})["enabled"] = (
        value("d435_scout_enabled").lower() == "true"
        and value("synthetic_camera").lower() != "true"
    )
    mission.setdefault("mechanism", {})["home_z_on_grab_return"] = True
    # Hook observation is disabled in this launch. Keep its positive orbit-height
    # setting untouched; the signed D405 optical offset is applied below to the
    # tracking camera transform instead.
    with tempfile.NamedTemporaryFile(
        "w", suffix="_grab_patrol.yaml", delete=False
    ) as f:
        yaml.safe_dump(mission, f, sort_keys=False)
        mission_path = f.name
    path = Path(tracking_source).expanduser()
    robot = yaml.safe_load(path.read_text())
    # One limits section is authoritative for this launch. Translate Q3's
    # joint interval through the calibrated motor direction into ID5 degrees.
    limits = unified["software_limits"]
    joint_limits = limits.get("joint_limits_deg", {})
    servo_limits = limits.get("dynamixel_limits_deg", {})
    if (not all(name in joint_limits for name in ("q1", "q2", "q3"))
            or not all(all(k in joint_limits[name] for k in ("min_deg", "max_deg"))
                       for name in ("q1", "q2", "q3"))
            or not all(f"id{i}" in servo_limits for i in (2, 3, 4))
            or not all(all(k in servo_limits[f"id{i}"] for k in ("min_deg", "max_deg"))
                       for i in (2, 3, 4))):
        raise ValueError("software_limits must define q1-q3 and Dynamixel IDs 2-4 intervals")
    for interval in [joint_limits[name] for name in ("q1", "q2", "q3")] + [
        servo_limits[f"id{i}"] for i in (2, 3, 4)
    ]:
        low, high = float(interval["min_deg"]), float(interval["max_deg"])
        if not math.isfinite(low) or not math.isfinite(high) or low >= high:
            raise ValueError("software_limits angles must be finite increasing intervals")
    # ID03 closes toward larger angles and ID04 toward smaller angles. Derive
    # grasp endpoints from the same authoritative limits used by ee_grab.
    harvest_effective_cfg = yaml.safe_load(Path(harvest_source).read_text())
    harvest_effective_cfg["grasp_close_degrees"] = [
        float(servo_limits["id3"]["max_deg"]),
        float(servo_limits["id4"]["min_deg"]),
    ]
    with tempfile.NamedTemporaryFile(
        "w", suffix="_grab_harvest_effective.yaml", delete=False
    ) as f:
        yaml.safe_dump(harvest_effective_cfg, f, sort_keys=False)
        harvest_source = f.name
    grab_cfg, _ = load(harvest_source)
    robot["joint_limits_deg"] = [
        [joint_limits[name]["min_deg"], joint_limits[name]["max_deg"]]
        for name in ("q1", "q2", "q3")
    ]
    for motor_id in (2, 3, 4):
        interval = servo_limits[f"id{motor_id}"]
        low, high = interval["min_deg"], interval["max_deg"]
        robot["dxl_params"][f"DXL_{motor_id}_MIN_DEG"] = low
        robot["dxl_params"][f"DXL_{motor_id}_MAX_DEG"] = high
    q3 = robot["can_mixed_backend"]["q3"]
    q3_direction = float(q3["direction"])
    if q3_direction not in (-1.0, 1.0):
        raise ValueError("can_mixed_backend.q3.direction must be -1 or 1")
    q3_trim = float(q3.get("angle_trim_deg", 0.0))
    q3_motor_bounds = sorted(
        180.0 + (float(angle) - q3_trim) / q3_direction
        for angle in (joint_limits["q3"]["min_deg"], joint_limits["q3"]["max_deg"])
    )
    robot["dxl_params"]["DXL_5_MIN_DEG"] = q3_motor_bounds[0]
    robot["dxl_params"]["DXL_5_MAX_DEG"] = q3_motor_bounds[1]
    if value("backend") == "sim":
        robot["z_tracking"]["sim_initial_position_m"] = grab_cfg[
            "simulation_z_initial_m"
        ]
    # This is the new gripper's explicit configuration, applied to both vision
    # and measured camera TF. Existing launches continue using their own files.
    pitch = math.radians(grab_cfg["camera_pitch_down_deg"])
    reference = math.radians(robot["target"]["camera_reference_yaw_deg"])
    extension = robot["ik_solver_params"]["Link4"] * 0.001
    translation = [
        -extension * math.cos(reference),
        -extension * math.sin(reference),
        grab_cfg["camera_height_m"],
    ]
    robot["target"]["camera_to_end_effector"] = [
        [1.0, 0.0, 0.0, translation[0]],
        [0.0, -math.sin(pitch), math.cos(pitch), translation[1]],
        [0.0, -math.cos(pitch), -math.sin(pitch), translation[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]
    robot["target"]["camera_depth_origin_x_m"] = grab_cfg[
        "camera_depth_origin_x_m"
    ]
    robot["dxl_params"]["DXL_IDs"] = [5]
    ee_config = yaml.safe_load(Path(ee_source).read_text())
    ee_config["roll_limits_deg"] = [servo_limits["id2"]["min_deg"], servo_limits["id2"]["max_deg"]]
    ee_config["right_limits_deg"] = [servo_limits["id3"]["min_deg"], servo_limits["id3"]["max_deg"]]
    ee_config["left_limits_deg"] = [servo_limits["id4"]["min_deg"], servo_limits["id4"]["max_deg"]]
    robot["dxl_params"]["grab_socket"] = ee_config["socket"]
    with tempfile.NamedTemporaryFile(
        "w", suffix="_grab_ee.yaml", delete=False
    ) as f:
        yaml.safe_dump(ee_config, f, sort_keys=False)
        ee_effective = f.name
    # Resolve model paths before placing an effective config in /tmp.
    from vision_pkg.modules.image_servo import resolve_weights

    robot["detector"]["weights"] = str(
        resolve_weights(unified_path, robot["detector"]["weights"])
    )
    with tempfile.NamedTemporaryFile(
        "w", suffix="_grab_tracking.yaml", delete=False
    ) as f:
        yaml.safe_dump(robot, f, sort_keys=False)
        effective = f.name
    parent = (
        Path(get_package_share_directory("my_nav_package"))
        / "launch/patrol_approach.launch.py"
    )
    args = {
        k: value(k)
        for k in (
            "mode",
            "backend",
            "synthetic_camera",
            "show_window",
            "record_video",
            "video_output",
            "auto_start",
            "d435_scout_enabled",
            "start_crawler",
            "start_lidar",
            "start_navigation",
            "start_rviz",
        )
    }
    args.update(
        config_file=mission_path,
        tracking_config=effective,
        grab_enabled="true",
        hook_observation_enabled="false",
        grab_config=harvest_source,
        grab_ee_config=ee_effective,
    )
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(parent)), launch_arguments=args.items()
        )
    ]


def generate_launch_description():
    vision = Path(get_package_share_directory("vision_pkg"))
    defaults = dict(
        mode="stationary",
        backend="sim",
        synthetic_camera="true",
        show_window="false",
        record_video="false",
        video_output="",
        auto_start="false",
        d435_scout_enabled="true",
        start_crawler="false",
        start_lidar="false",
        start_navigation="false",
        start_rviz="false",
        unified_config=str(vision / "config/vision_grab_harvest.yaml"),
        tracking_config="",
        config_file="",
        grab_config="",
        grab_ee_config="",
    )
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=build)]
    )
