"""D405-only supervised patrol. Default: simulated arm, stationary base.

Does not include navigation_all/crawler_auto_harvest or teleop keyboard launch:
those start competing legacy owners or bypass the supervised velocity gate.
"""
import math
from pathlib import Path
import yaml

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from my_nav_package.localization import require_localization_backend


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
    from harvest_task_pkg.straight_patrol import resolve_motion_settings
    validate(cfg)
    backend=value('backend')
    mode=value('mode')
    if backend not in ('sim','can_mixed','dynamixel') or mode not in ('stationary','navigation'):
        raise ValueError('invalid backend or mode')
    straight=boolean('straight_patrol')
    use_imu_fusion=boolean('use_imu_fusion')
    straight_parameters={}
    if straight:
        if mode!='navigation' or boolean('start_navigation') or boolean('auto_start'):
            raise ValueError('Straight patrol requires navigation mode, start_navigation:=false and auto_start:=false')
        distance,speed,_,_,direction=resolve_motion_settings(
            cfg, distance_override=value('straight_distance_m'),
            speed_override=value('straight_speed_m_s'),
            direction_override=value('straight_start_direction'))
        straight_parameters=dict(straight_patrol=True,straight_distance_m=distance,
            straight_speed_m_s=speed,straight_start_direction=direction)
    synthetic=boolean('synthetic_camera')
    grab=boolean('grab_enabled')
    hook=boolean('hook_observation_enabled')
    d435_scout=bool(grab and not synthetic and boolean('d435_scout_enabled')
        and cfg.get('scout_camera',{}).get('enabled',False))
    if grab and hook:raise ValueError('select grab or hook observation for this launch')
    hook_peduncle_confidence=robot['detector']['confidence']
    if hook:
        with Path(value('hook_config')).open(encoding='utf-8') as stream:
            hook_cfg=yaml.load(stream,Loader=module.UniqueKeyLoader)
        hook_peduncle_confidence=hook_cfg['detector']['peduncle_confidence']
    if synthetic and backend!='sim':
        raise ValueError('synthetic_camera is allowed only with backend sim')
    if mode=='navigation' and backend=='sim' and boolean('start_crawler'):
        raise ValueError('simulated arm cannot authorize a real crawler; set start_crawler:=false')
    # Fail before ANY hardware node is spawned. A missing include discovered
    # halfway through launch can otherwise leave camera/serial owners behind.
    if mode=='navigation':
        required=[]
        nav_share=Path(get_package_share_directory('my_nav_package'))
        if boolean('start_lidar'):
            required += [nav_share/'launch/patrol_lidar.launch.py',Path(value('lidar_config'))]
        if boolean('start_navigation'):
            require_localization_backend(value('localization'))
            required += [nav_share/'launch/navigation.launch.py',Path(value('map')),Path(value('nav_params'))]
            if use_imu_fusion:
                required.append(Path(value('imu_fusion_config')))
        if boolean('start_rviz'):
            required.append(Path(value('rviz_config')))
        for path in required:
            if not path.is_file():
                raise FileNotFoundError(f'Patrol startup asset missing: {path}. Build my_nav_package and source install/setup.bash.')
        if use_imu_fusion and boolean('start_navigation'):
            try:
                get_package_share_directory('robot_localization')
            except PackageNotFoundError as exc:
                raise RuntimeError(
                    'IMU fusion requires ros-humble-robot-localization; install it and source ROS.') from exc
    yaw=sum(cfg['mechanism']['exploration_joints_deg'])
    if abs(math.remainder(yaw-robot['target']['goal_yaw_deg'],360))>1e-3:
        raise ValueError('exploration joint sum and target.goal_yaw_deg must match; camera_reference_yaw is separate')
    track=dict(robot['tracking'])
    track.update(config_file=str(tracking),mission_config=str(config),backend=backend,
        startup_mode='configured',harvest_cycle_enabled=False,require_ee_ready=False,z_tracking_enabled=True,
        defer_hardware_open=True,
        frame_id=robot['y_stage_tracking']['world_frame_id'],goal_topic='/patrol/unused_pose_goal')
    prepare=boolean('prepare_on_launch')
    fixed_base=prepare and mode=='stationary' and not boolean('start_crawler') and not boolean('start_navigation')
    actions=[LogInfo(msg=f'Patrol config: {config}; tracking: {tracking}; mode={mode}; backend={backend}'),
        Node(package='arm_controller_pkg',executable='arm_grab_tracker' if grab else 'arm_patrol_tracker',output='screen',parameters=[track]),
        Node(package='vision_pkg',executable='vision_service_realtime',output='screen',parameters=[dict(
            config_file=str(tracking),mission_config=str(config),mission_enabled=True,
            synthetic_camera=synthetic,show_window=boolean('show_window'),y_stage_enabled=True,
            record_video=boolean('record_video'),video_output=value('video_output'),
            z_tracking_enabled=True,harvest_cycle_enabled=False,
            d435_scout_enabled=d435_scout,
            hook_peduncle_confidence=float(hook_peduncle_confidence),
            publish_hook_observations=grab or hook or boolean('publish_hook_observations'))]),
        Node(package='vision_pkg' if grab else 'harvest_task_pkg',executable='grab_patrol_supervisor' if grab else 'patrol_supervisor',output='screen',parameters=[dict(
            config_file=str(config),mode=mode,backend=backend,keyboard=False,auto_start=boolean('auto_start'),
            prepare_on_launch=prepare,stationary_confirmed_on_launch=fixed_base,
            d435_scout_enabled=d435_scout,
            hook_observation_enabled=hook,**straight_parameters)])]
    if fixed_base:
        actions.insert(0,LogInfo(msg='Fixed-base mode: prepare arm, Y, Z and EE with the base physically secured. '
            'Exploration waits for /patrol/start.'))
    if grab:
        ee_config_path = Path(value('grab_ee_config') or (
            Path(get_package_share_directory('ee_grab_pkg')) / 'config/grab.yaml'
        )).expanduser().resolve()
        with ee_config_path.open(encoding='utf-8') as stream:
            ee_config = yaml.load(stream, Loader=module.UniqueKeyLoader)
        arrival_deg = ee_config.get('arrival_deg') if isinstance(ee_config, dict) else None
        if type(arrival_deg) not in (int, float) or not math.isfinite(arrival_deg) or arrival_deg <= 0:
            raise ValueError('EE arrival_deg must be finite and positive')
        actions += [Node(package='ee_grab_pkg',executable='ee_grab',output='screen',parameters=[dict(
            config_file=str(ee_config_path),backend='sim' if backend=='sim' else 'shared')]),
            Node(package='vision_pkg',executable='grab_harvest',output='screen',parameters=[dict(
                config_file=value('grab_config'),tracking_config=str(tracking),backend=backend,
                ee_arrival_deg=float(arrival_deg),
                fixed_frame=robot['y_stage_tracking']['world_frame_id'])]),
            Node(package='vision_pkg',executable='grab_preview',output='screen',parameters=[dict(
                config_file=value('grab_config'),fixed_frame=robot['y_stage_tracking']['world_frame_id'],
                show_window=False)])]
    if hook:
        if 'hook_observation' not in cfg:
            raise ValueError('hook_observation_enabled needs hook_observation settings in mission YAML')
        actions.append(Node(package='vision_pkg',executable='hook_observer',output='screen',parameters=[dict(
            config_file=value('hook_config'),mission_config=str(config),source='ros',
            fixed_frame=robot['y_stage_tracking']['world_frame_id'],camera_frame='d405_color_optical',
            allow_camera_local=False,show_window=boolean('show_window'),use_detector=False)]))
    if mode=='navigation':
        if boolean('start_crawler'):
            # Instantiate transport only: existing crawler_control.launch.py
            # also starts a keyboard directly on cmd_vel_cr, bypassing the gate.
            actions.append(Node(package='cart_controller_pkg',executable='twist_to_crawler_converter',
                output='screen',remappings=[('/cmd_vel','/cmd_vel_cr')]))
            crawler_parameters = ([dict(odom_topic='/wheel/odom', publish_odom_tf=False,
                odom_linear_velocity_variance=0.0016, odom_angular_velocity_variance=0.04)]
                if use_imu_fusion else [])
            actions.append(Node(package='crawler_robot_pkg',executable='crawler_controller_serial',
                output='screen',parameters=crawler_parameters))
        if boolean('start_lidar'):
            actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
                Path(get_package_share_directory('my_nav_package'))/'launch/patrol_lidar.launch.py')),
                launch_arguments={'lidar_config':value('lidar_config')}.items()))
        if boolean('start_navigation'):
            actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
                Path(get_package_share_directory('my_nav_package'))/'launch/navigation.launch.py')),
                launch_arguments={'map':value('map'),'params_file':value('nav_params'),
                    'localization':value('localization'),
                    'use_imu_fusion':value('use_imu_fusion'),
                    'imu_fusion_config':value('imu_fusion_config')}.items()))
        if boolean('start_rviz'):
            actions.append(Node(package='rviz2',executable='rviz2',name='patrol_rviz',output='screen',
                arguments=['-d',value('rviz_config'),'-f','odom' if straight else value('rviz_fixed_frame')],
                parameters=[dict(use_sim_time=False)]))
            if not straight:
                actions.append(LogInfo(msg='RViz map uses Transient Local QoS (late join supported). '
                    'Set the real map pose with 2D Pose Estimate before s. '
                    'PointCloud2 needs the map->odom transform; 2D Goal Pose registers /rviz_goal_pose only.'))
    return actions


def generate_launch_description():
    from harvest_task_pkg.straight_patrol import DEFAULT_DISTANCE_M, DEFAULT_SPEED_M_S

    task=Path(get_package_share_directory('harvest_task_pkg'))
    vision=Path(get_package_share_directory('vision_pkg'))
    nav=Path(get_package_share_directory('my_nav_package'))
    defaults=dict(grab_enabled='false',grab_config=str(vision/'config/grab_harvest.yaml'),
        grab_ee_config='',config_file=str(task/'config/patrol_approach.yaml'),
        tracking_config=str(vision/'config/vision_xy_tracking.yaml'),mode='stationary',backend='sim',
        synthetic_camera='true',show_window='false',auto_start='false',prepare_on_launch='false',start_crawler='true',
        record_video='false',video_output='',
        publish_hook_observations='false',d435_scout_enabled='true',
        hook_observation_enabled='true',hook_config=str(vision/'config/hook_observation.yaml'),
        start_rviz='true',rviz_config=str(nav/'rviz/patrol_approach.rviz'),rviz_fixed_frame='map',
        lidar_config=str(Path(get_package_share_directory('livox_ros_driver2'))/'config/MID360_config.json'),
        start_lidar='true',start_navigation='true',map=str(nav/'maps/maps.yaml'),
        localization='emcl2',
        use_imu_fusion='false',imu_fusion_config=str(nav/'config/imu_fusion.yaml'),
        straight_patrol='false',straight_distance_m=str(DEFAULT_DISTANCE_M),
        straight_speed_m_s=str(DEFAULT_SPEED_M_S),straight_start_direction='',
        nav_params=str(nav/'config/nav2_params.yaml'))
    return LaunchDescription([*[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()],
                              OpaqueFunction(function=build)])
