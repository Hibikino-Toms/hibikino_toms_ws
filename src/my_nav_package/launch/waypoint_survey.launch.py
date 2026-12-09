"""Drive the crawler manually and read waypoints in the saved map."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav_share = FindPackageShare('my_nav_package')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value=PathJoinSubstitution([nav_share, 'maps', 'maps.yaml']),
            description='Saved map used by the navigation patrol.'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([nav_share, 'config', 'nav2_params.yaml']),
            description='Parameters for localization, map server and pointcloud-to-scan conversion.'),
        DeclareLaunchArgument(
            'localization', default_value='emcl2', choices=['amcl', 'emcl2'],
            description='Global localization backend.'),
        DeclareLaunchArgument(
            'use_imu_fusion', default_value='false',
            description='Use the same odometry mode as the navigation patrol.'),
        DeclareLaunchArgument(
            'start_lidar', default_value='true',
            description='Start the MID360 driver. Set false to use an existing driver.'),
        DeclareLaunchArgument(
            'start_keyboard', default_value='true',
            description='Open a keyboard teleop terminal.'),
        DeclareLaunchArgument(
            'linear_speed', default_value='0.158', description='Initial teleop speed in m/s.'),
        DeclareLaunchArgument(
            'angular_speed', default_value='0.75', description='Initial teleop turn rate in rad/s.'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                nav_share, 'launch', 'navigation_with_crawler.launch.py',
            ])),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('params_file'),
                'localization': LaunchConfiguration('localization'),
                'use_imu_fusion': LaunchConfiguration('use_imu_fusion'),
                'start_lidar': LaunchConfiguration('start_lidar'),
                'localization_only': 'true',
                'start_rviz': 'false',
                'cmd_vel_topic': '/cmd_vel_cr',
            }.items(),
        ),
        Node(package='rviz2', executable='rviz2', name='waypoint_survey_rviz', output='screen',
             arguments=['-d', PathJoinSubstitution([nav_share, 'rviz', 'waypoint_survey.rviz'])]),
        Node(package='my_nav_package', executable='waypoint_survey', output='screen'),
        Node(
            package='teleop_twist_keyboard', executable='teleop_twist_keyboard',
            name='waypoint_survey_keyboard', output='screen', prefix='xterm -e',
            condition=IfCondition(LaunchConfiguration('start_keyboard')),
            parameters=[{
                'speed': ParameterValue(LaunchConfiguration('linear_speed'), value_type=float),
                'turn': ParameterValue(LaunchConfiguration('angular_speed'), value_type=float),
            }],
            remappings=[('cmd_vel', '/cmd_vel_cr')],
        ),
        LogInfo(msg='Set the initial pose in RViz (2D Pose Estimate). '
                    'Stop at a waypoint and call /waypoint_survey/capture to read x, y, yaw.'),
    ])
