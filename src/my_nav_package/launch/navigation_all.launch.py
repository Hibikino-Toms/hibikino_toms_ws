"""Start the existing crawler, LiDAR, harvest and navigation components."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from my_nav_package.localization import require_localization_backend


def check_localization(context):
    require_localization_backend(LaunchConfiguration('localization').perform(context))
    return []


def generate_launch_description():
    """Compose navigation; initial pose and goal are set in RViz after startup."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'start_crawler', default_value='true',
            description='Start crawler control (false if already running).'),
        DeclareLaunchArgument(
            'start_lidar', default_value='true',
            description='Start LiDAR and its RViz (false if already running).'),
        DeclareLaunchArgument(
            'localization', default_value='emcl2', choices=['amcl', 'emcl2'],
            description='Global localization backend.'),
        DeclareLaunchArgument(
            'use_imu_fusion', default_value='false',
            description='Fuse wheel speed and bias-corrected Livox gyro for Nav2.'),
        DeclareLaunchArgument(
            'imu_fusion_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('my_nav_package'), 'config', 'imu_fusion.yaml',
            ]),
            description='Bias corrector and EKF parameters.'),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.expanduser(
                '~/hibikino_toms_ws/src/my_nav_package/maps/maps.yaml'),
            description='Map YAML saved by map_saver_cli.'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('my_nav_package'), 'config', 'nav2_params.yaml',
            ]),
            description='Nav2 parameters file.'),
        OpaqueFunction(function=check_localization),

        # 呼び出すLaunchを変更するときは、各package名・ファイル名を編集する。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('cart_controller_pkg'),
                'launch', 'crawler_control.launch.py',
            ])),
            condition=IfCondition(LaunchConfiguration('start_crawler')),
            launch_arguments={
                'use_imu_fusion': LaunchConfiguration('use_imu_fusion'),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('livox_ros_driver2'),
                'launch', 'rviz_MID360_launch.py',
            ])),
            condition=IfCondition(LaunchConfiguration('start_lidar')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('harvest_task_pkg'),
                'launch', 'crawler_auto_harvest.launch.py',
            ])),
        ),
        Node(
            package='crawler_robot_pkg',
            executable='crawler_control_vel',
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('my_nav_package'),
                'launch', 'navigation.launch.py',
            ])),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('params_file'),
                'localization': LaunchConfiguration('localization'),
                'use_imu_fusion': LaunchConfiguration('use_imu_fusion'),
                'imu_fusion_config': LaunchConfiguration('imu_fusion_config'),
            }.items(),
        ),
    ])
