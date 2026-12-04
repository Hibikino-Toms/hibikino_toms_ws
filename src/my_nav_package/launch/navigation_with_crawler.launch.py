"""Start Nav2, the crawler base, the MID360 driver, and RViz."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav_share = FindPackageShare('my_nav_package')
    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=PathJoinSubstitution([nav_share, 'maps', 'maps.yaml']),
            description='Map YAML to load in Nav2.'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([nav_share, 'config', 'nav2_params.yaml']),
            description='Nav2 parameters file.'),
        DeclareLaunchArgument(
            'start_lidar', default_value='true',
            description='Start the MID360 driver (false if already running).'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                nav_share, 'launch', 'patrol_lidar.launch.py',
            ])),
            condition=IfCondition(LaunchConfiguration('start_lidar')),
        ),
        # Nav2's velocity smoother publishes the final Twist on /cmd_vel.
        Node(
            package='cart_controller_pkg', executable='twist_to_crawler_converter',
            output='screen',
        ),
        Node(
            package='crawler_robot_pkg', executable='crawler_controller_serial',
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                nav_share, 'launch', 'navigation.launch.py',
            ])),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('params_file'),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('nav2_bringup'), 'launch', 'rviz_launch.py',
            ])),
        ),
    ])
