"""D405-only supervised patrol. Default: simulated arm, stationary base.

Does not include navigation_all/crawler_auto_harvest or teleop keyboard launch:
those start competing legacy owners or bypass the supervised velocity gate.
"""
import math
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def build(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    def boolean(name):
        v=value(name).lower()
        if v not in ('true','false'):
            raise ValueError(name+' must be true or false')
        return v=='true'
    config=Path(value('config_file')).expanduser().resolve()
    tracking=Path(value('tracking_config')).expanduser().resolve()
    # Reuse the unified launch's duplicate-key rejecting YAML parser.
    import importlib.util
    parser=Path(get_package_share_directory('vision_pkg'))/'launch/vision_xy_tracking.launch.py'
    spec=importlib.util.spec_from_file_location('tracking_config_parser',parser)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    with config.open(encoding='utf-8') as stream:
        cfg=yaml.load(stream,Loader=module.UniqueKeyLoader)
    with tracking.open(encoding='utf-8') as stream:
        robot=yaml.load(stream,Loader=module.UniqueKeyLoader)
    if cfg.get('config_schema')!='patrol_approach/v1' or robot.get('config_schema')!='vision_xy_tracking/v1':
        raise ValueError('unsupported mission or unified tracking schema')
    from harvest_task_pkg.patrol_settings import validate
    validate(cfg)
    backend=value('backend')
    mode=value('mode')
    if backend not in ('sim','can_mixed','dynamixel') or mode not in ('stationary','navigation'):
        raise ValueError('invalid backend or mode')
    synthetic=boolean('synthetic_camera')
    if synthetic and backend!='sim':
        raise ValueError('synthetic_camera is allowed only with backend sim')
    if mode=='navigation' and backend=='sim' and boolean('start_crawler'):
        raise ValueError('simulated arm cannot authorize a real crawler; set start_crawler:=false')
    yaw=sum(cfg['mechanism']['exploration_joints_deg'])
    if abs(math.remainder(yaw-robot['target']['goal_yaw_deg'],360))>1e-3:
        raise ValueError('exploration joint sum and target.goal_yaw_deg must match; camera_reference_yaw is separate')
    track=dict(robot['tracking'])
    track.update(config_file=str(tracking),mission_config=str(config),backend=backend,
        startup_mode='configured',harvest_cycle_enabled=False,require_ee_ready=False,z_tracking_enabled=True,
        defer_hardware_open=True,
        frame_id=robot['y_stage_tracking']['world_frame_id'],goal_topic='/patrol/unused_pose_goal')
    actions=[LogInfo(msg=f'Patrol config: {config}; tracking: {tracking}; mode={mode}; backend={backend}'),
        Node(package='arm_controller_pkg',executable='arm_patrol_tracker',output='screen',parameters=[track]),
        Node(package='vision_pkg',executable='vision_service_realtime',output='screen',parameters=[dict(
            config_file=str(tracking),mission_config=str(config),mission_enabled=True,
            synthetic_camera=synthetic,show_window=boolean('show_window'),y_stage_enabled=True,
            z_tracking_enabled=True,harvest_cycle_enabled=False)]),
        Node(package='harvest_task_pkg',executable='patrol_supervisor',output='screen',parameters=[dict(
            config_file=str(config),mode=mode,backend=backend,keyboard=False,auto_start=boolean('auto_start'))])]
    if mode=='navigation':
        if boolean('start_crawler'):
            # Instantiate transport only: existing crawler_control.launch.py
            # also starts a keyboard directly on cmd_vel_cr, bypassing the gate.
            actions += [Node(package='cart_controller_pkg',executable='twist_to_crawler_converter',
                output='screen',remappings=[('/cmd_vel','/cmd_vel_cr')]),
                Node(package='crawler_robot_pkg',executable='crawler_controller_serial',output='screen')]
        if boolean('start_lidar'):
            actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
                Path(get_package_share_directory('livox_ros_driver2'))/'launch/rviz_MID360_launch.py'))))
        if boolean('start_navigation'):
            actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
                Path(get_package_share_directory('my_nav_package'))/'launch/navigation.launch.py')),
                launch_arguments={'map':value('map'),'params_file':value('nav_params')}.items()))
    return actions


def generate_launch_description():
    task=Path(get_package_share_directory('harvest_task_pkg'))
    vision=Path(get_package_share_directory('vision_pkg'))
    nav=Path(get_package_share_directory('my_nav_package'))
    defaults=dict(config_file=str(task/'config/patrol_approach.yaml'),
        tracking_config=str(vision/'config/vision_xy_tracking.yaml'),mode='stationary',backend='sim',
        synthetic_camera='true',show_window='false',auto_start='false',start_crawler='true',
        start_lidar='true',start_navigation='true',map=str(nav/'maps/maps.yaml'),
        nav_params=str(nav/'config/nav2_params.yaml'))
    return LaunchDescription([*[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()],
                              OpaqueFunction(function=build)])
