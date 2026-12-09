"""Repeat the configured Nav2 waypoints with the crawler and localization stack."""

import math
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def build(context):
    path = Path(LaunchConfiguration('unified_config').perform(context)).expanduser()
    config = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(config, dict) or config.get('config_schema') != 'vision_grab_harvest/v1':
        raise ValueError(f'{path} must use the vision_grab_harvest/v1 schema')
    navigation = config['patrol']['navigation']
    waypoints = navigation.get('waypoints')
    if not isinstance(waypoints, list) or len(waypoints) < 2:
        raise ValueError('Set at least two points in patrol.navigation.waypoints')
    route = []
    for waypoint in waypoints:
        if not isinstance(waypoint, dict) or any(
                type(waypoint.get(axis)) not in (int, float)
                or not math.isfinite(waypoint[axis]) for axis in ('x', 'y', 'yaw')):
            raise ValueError('Each patrol waypoint requires finite x, y, and yaw values')
        route.extend(float(waypoint[axis]) for axis in ('x', 'y', 'yaw'))

    patrol = Node(
        package='my_nav_package', executable='navigation_patrol', output='screen',
        parameters=[dict(
            waypoints=route,
            frame_id=navigation['frame_id'],
            action_name=navigation['action_name'],
        )],
    )

    def stop_stack_on_patrol_exit(_event, launch_context):
        if launch_context.is_shutdown:
            return []
        return [Shutdown(reason='Navigation patrol exited')]

    return [
        RegisterEventHandler(OnProcessExit(
            target_action=patrol, on_exit=stop_stack_on_patrol_exit,
        )),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('my_nav_package'), 'launch', 'navigation_with_crawler.launch.py',
            ])),
            condition=IfCondition(LaunchConfiguration('start_stack')),
            launch_arguments={
                'localization': LaunchConfiguration('localization'),
                'use_imu_fusion': LaunchConfiguration('use_imu_fusion'),
                'imu_fusion_config': LaunchConfiguration('imu_fusion_config'),
            }.items(),
        ),
        patrol,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'unified_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('vision_pkg'), 'config', 'vision_grab_harvest.yaml',
            ]),
            description='YAML containing patrol.navigation.waypoints.'),
        DeclareLaunchArgument(
            'start_stack', default_value='true',
            description='Start Nav2, LiDAR, crawler, and RViz. Set false if already running.'),
        DeclareLaunchArgument(
            'localization', default_value='emcl2', choices=['amcl', 'emcl2'],
            description='Global localization backend.'),
        DeclareLaunchArgument(
            'use_imu_fusion', default_value='false',
            description='Use bias-corrected Livox gyro fused with crawler odometry.'),
        DeclareLaunchArgument(
            'imu_fusion_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('my_nav_package'), 'config', 'imu_fusion.yaml',
            ]),
            description='Bias corrector and EKF parameters.'),
        OpaqueFunction(function=build),
    ])
