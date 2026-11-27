"""Two-finger variant of the supervised D405 patrol; simulation is default."""

import importlib.util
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

    grab_cfg, _ = load(value("grab_config"))
    mission = yaml.safe_load(Path(value("config_file")).read_text())
    if value("synthetic_camera").lower() == "true":
        mission["simulation"]["targets_camera_m"] = [
            grab_cfg["simulation_target_camera_m"]
        ]
    mission["hook_observation"]["camera_height_above_j3_m"] = grab_cfg[
        "camera_height_m"
    ]
    with tempfile.NamedTemporaryFile(
        "w", suffix="_grab_patrol.yaml", delete=False
    ) as f:
        yaml.safe_dump(mission, f, sort_keys=False)
        mission_path = f.name
    path = Path(value("tracking_config")).expanduser()
    robot = yaml.safe_load(path.read_text())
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
    robot["joint_limits_deg"][2] = [-95.0, 95.0]
    robot["dxl_params"]["DXL_IDs"] = [5]
    robot["dxl_params"].update(
        DXL_5_MIN_DEG=85.0,
        DXL_5_MAX_DEG=275.0,
        grab_socket=yaml.safe_load(Path(value("grab_ee_config")).read_text())["socket"],
    )
    # Resolve model paths before placing an effective config in /tmp.
    from vision_pkg.modules.image_servo import resolve_weights

    robot["detector"]["weights"] = str(
        resolve_weights(path, robot["detector"]["weights"])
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
            "auto_start",
            "config_file",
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
        grab_config=value("grab_config"),
        grab_ee_config=value("grab_ee_config"),
    )
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(parent)), launch_arguments=args.items()
        )
    ]


def generate_launch_description():
    vision = Path(get_package_share_directory("vision_pkg"))
    task = Path(get_package_share_directory("harvest_task_pkg"))
    ee = Path(get_package_share_directory("ee_grab_pkg"))
    defaults = dict(
        mode="stationary",
        backend="sim",
        synthetic_camera="true",
        show_window="false",
        auto_start="false",
        start_crawler="false",
        start_lidar="false",
        start_navigation="false",
        start_rviz="false",
        tracking_config=str(vision / "config/vision_xy_tracking.yaml"),
        config_file=str(task / "config/patrol_approach.yaml"),
        grab_config=str(vision / "config/grab_harvest.yaml"),
        grab_ee_config=str(ee / "config/grab.yaml"),
    )
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=build)]
    )
