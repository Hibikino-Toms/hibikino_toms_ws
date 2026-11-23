"""Start crawler control, LiDAR/RViz and SLAM using the existing launch files."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Compose the mapping session without duplicating child launch contents."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'start_crawler', default_value='true',
            description='Start crawler control (false if already running).'),
        DeclareLaunchArgument(
            'start_lidar', default_value='true',
            description='Start LiDAR and its RViz (false if already running).'),

        # 呼び出すLaunchを変更するときは、各package名・ファイル名を編集する。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('cart_controller_pkg'),
                'launch', 'crawler_control.launch.py',
            ])),
            condition=IfCondition(LaunchConfiguration('start_crawler')),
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
                FindPackageShare('my_nav_package'),
                'launch', 'slam.launch.py',
            ])),
        ),
    ])
