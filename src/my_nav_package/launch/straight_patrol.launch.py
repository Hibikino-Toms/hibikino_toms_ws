"""Launch standalone crawler patrol with optional MID360 heading input."""

from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from harvest_task_pkg.straight_patrol import resolve_motion_settings


def build(context):
    config_path = Path(LaunchConfiguration('unified_config').perform(context)).expanduser()
    config = yaml.safe_load(config_path.read_text(encoding='utf-8'))
    if not isinstance(config, dict) or config.get('config_schema') != 'vision_grab_harvest/v1':
        raise ValueError(f'{config_path} must use the vision_grab_harvest/v1 schema')
    distance, speed, forward_min, reverse_min, direction = resolve_motion_settings(
        config.get('patrol'),
        distance_override=LaunchConfiguration('straight_distance_m').perform(context),
        speed_override=LaunchConfiguration('straight_speed_m_s').perform(context),
        direction_override=LaunchConfiguration('straight_start_direction').perform(context),
    )
    start_crawler = IfCondition(LaunchConfiguration('start_crawler'))
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('my_nav_package'), 'launch', 'patrol_lidar.launch.py',
            ])),
            condition=IfCondition(LaunchConfiguration('start_lidar')),
        ),
        Node(
            package='cart_controller_pkg', executable='twist_to_crawler_converter',
            output='screen', remappings=[('/cmd_vel', '/cmd_vel_cr')],
            condition=start_crawler,
        ),
        Node(
            package='crawler_robot_pkg', executable='crawler_controller_serial',
            output='screen', condition=start_crawler,
        ),
        Node(
            package='harvest_task_pkg', executable='straight_patrol', output='screen',
            parameters=[dict(straight_distance_m=distance, straight_speed_m_s=speed,
                             straight_start_direction=direction,
                             min_forward_command_m_s=forward_min, min_reverse_command_m_s=reverse_min)],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'unified_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('vision_pkg'), 'config', 'vision_grab_harvest.yaml',
            ]),
            description='Unified YAML containing patrol.navigation.straight_patrol.'),
        DeclareLaunchArgument('straight_distance_m', default_value='',
                              description='Override the one-way distance in the unified YAML.'),
        DeclareLaunchArgument('straight_speed_m_s', default_value='',
                              description='Override the commanded speed in the unified YAML.'),
        DeclareLaunchArgument('straight_start_direction', default_value='',
                              description='Override the first leg: 1 forward, -1 reverse.'),
        DeclareLaunchArgument('start_crawler', default_value='true'),
        DeclareLaunchArgument('start_lidar', default_value='true'),
        OpaqueFunction(function=build),
    ])
