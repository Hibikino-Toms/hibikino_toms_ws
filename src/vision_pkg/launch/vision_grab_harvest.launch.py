"""Two-finger variant of the supervised D405 patrol; simulation is default."""

import math
import tempfile
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import FindExecutable, LaunchConfiguration


def build(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    if value("backend") not in ("sim", "can_mixed"):
        raise ValueError(
            "grab hardware requires can_mixed with U2D2 IDs2..5 shared ownership"
        )
    straight = value("straight_patrol").lower() == "true"
    if straight:
        if (value("mode") != "navigation" or value("start_navigation").lower() != "false"
                or value("auto_start").lower() != "false"):
            raise ValueError("Straight patrol requires navigation mode, start_navigation:=false and auto_start:=false")
    try:
        import toms_moveit_totg  # noqa: F401
    except ImportError as exc:
        raise RuntimeError(
            "MoveIt trajectory module unavailable. Build toms_moveit_trajectory and source the workspace."
        ) from exc
    from ee_grab_pkg.transport import validate_angle_range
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
    mission = yaml.safe_load(Path(mission_source).read_text())
    straight_args = {}
    if straight:
        from harvest_task_pkg.straight_patrol import resolve_motion_settings

        distance, speed, _, _, direction = resolve_motion_settings(
            mission,
            distance_override=value("straight_distance_m"),
            speed_override=value("straight_speed_m_s"),
            direction_override=value("straight_start_direction"),
        )
        straight_args = dict(
            straight_distance_m=str(distance), straight_speed_m_s=str(speed),
            straight_start_direction=str(direction),
        )

    tracking_source = value("tracking_config") or materialize("tracking", "grab_tracking")
    harvest_source = value("grab_config") or materialize("harvest", "grab_harvest")
    ee_source = value("grab_ee_config") or materialize("ee", "grab_ee")

    grab_cfg, _ = load(harvest_source)
    if value("synthetic_camera").lower() == "true":
        mission.setdefault("simulation", {})["targets_camera_m"] = [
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
    command_margin = float(limits.get("joint_command_margin_deg", 2.0))
    recovery_allowance = float(limits.get("joint_recovery_allowance_deg", 2.0))
    if not math.isfinite(command_margin) or not 0.0 <= command_margin <= 5.0:
        raise ValueError("software_limits.joint_command_margin_deg must be within 0..5 degrees")
    if not math.isfinite(recovery_allowance) or not 0.0 <= recovery_allowance <= 5.0:
        raise ValueError("software_limits.joint_recovery_allowance_deg must be between 0 and 5 degrees")
    if (not all(name in joint_limits for name in ("q1", "q2", "q3"))
            or not all(all(k in joint_limits[name] for k in ("min_deg", "max_deg"))
                       for name in ("q1", "q2", "q3"))
            or not all(f"id{i}" in servo_limits for i in (2, 3, 4))
            or not all(all(k in servo_limits[f"id{i}"] for k in ("min_deg", "max_deg"))
                       for i in (2, 3, 4))):
        raise ValueError("software_limits must define q1-q3 and Dynamixel IDs 2-4 intervals")
    ee_ranges = {
        i: validate_angle_range(i, [servo_limits[f"id{i}"][k] for k in ("min_deg", "max_deg")])
        for i in (2, 3, 4)
    }
    command_joint_limits = []
    for name in ("q1", "q2", "q3"):
        low = float(joint_limits[name]["min_deg"])
        high = float(joint_limits[name]["max_deg"])
        if not math.isfinite(low) or not math.isfinite(high) or low >= high:
            raise ValueError("software_limits joint angles must be finite increasing intervals")
        if high - low <= 2.0 * command_margin:
            raise ValueError(f"{name} range is too narrow for the configured command margin")
        command_joint_limits.append([low + command_margin, high - command_margin])
    # ID03 closes toward larger angles and ID04 toward smaller angles. Derive
    # grasp endpoints from the same authoritative limits used by ee_grab.
    harvest_effective_cfg = yaml.safe_load(Path(harvest_source).read_text())
    harvest_effective_cfg["grasp_close_degrees"] = [
        ee_ranges[3][1],
        ee_ranges[4][0],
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
    robot["joint_command_limits_deg"] = command_joint_limits
    robot["joint_command_margin_deg"] = command_margin
    robot["joint_recovery_allowance_deg"] = recovery_allowance
    robot["can_mixed_backend"]["joint_recovery_allowance_deg"] = recovery_allowance
    for name in ("q1", "q2"):
        robot["can_mixed_backend"].setdefault(name, {})["upper_recovery_allowance_deg"] = (
            joint_limits[name].get("upper_recovery_allowance_deg", recovery_allowance)
        )
    for motor_id, (low, high) in ee_ranges.items():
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
    ee_config["feedback_fault_timeout_sec"] = mission.get("recovery", {}).get("dxl_feedback_fault_sec", 5.0)
    for motor_id, axis in enumerate(("roll", "right", "left"), start=2):
        ee_config[f"{axis}_limits_deg"] = list(ee_ranges[motor_id])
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
            "prepare_on_launch",
            "d435_scout_enabled",
            "start_crawler",
            "start_lidar",
            "start_navigation",
            "localization",
            "use_imu_fusion",
            "start_rviz",
            "straight_patrol",
        )
    }
    args.update(
        config_file=mission_path,
        tracking_config=effective,
        grab_enabled="true",
        hook_observation_enabled="false",
        grab_config=harvest_source,
        grab_ee_config=ee_effective,
        **straight_args,
    )
    patrol = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(parent)), launch_arguments=args.items()
    )
    reset_args = []
    if value("recover_y_no_speed_on_startup").lower() == "true":
        reset_args.append("--recover-no-speed")
    if value("recover_y_home_switch_on_startup").lower() == "true":
        reset_args.append("--recover-home-switch")
    if value("backend") == "sim" or (
            value("reset_y_fault_on_startup").lower() != "true" and not reset_args):
        return [patrol]

    reset_y = ExecuteProcess(
        cmd=[FindExecutable(name="ros2"), "run", "y_axis_controller_pkg",
             "y_axis_startup_reset", effective, *reset_args],
        output="screen",
    )

    def start_patrol_after_reset(event, launch_context):
        if launch_context.is_shutdown:
            return []
        if event.returncode != 0:
            raise RuntimeError("Y startup reset failed; see the Pico diagnostic above")
        return [patrol]

    return [
        RegisterEventHandler(OnProcessExit(target_action=reset_y, on_exit=start_patrol_after_reset)),
        reset_y,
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
        prepare_on_launch="false",
        reset_y_fault_on_startup="false",
        recover_y_no_speed_on_startup="false",
        recover_y_home_switch_on_startup="false",
        d435_scout_enabled="true",
        start_crawler="false",
        start_lidar="false",
        start_navigation="false",
        localization="emcl2",
        use_imu_fusion="false",
        start_rviz="false",
        straight_patrol="false",
        straight_distance_m="",
        straight_speed_m_s="",
        straight_start_direction="",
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
