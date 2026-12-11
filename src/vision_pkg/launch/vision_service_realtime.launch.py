from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=""),
        Node(package="vision_pkg", executable="vision_service_realtime",
             name="vision_service_realtime", output="screen",
             parameters=[{"config_file": LaunchConfiguration("config_file")}]),
    ])
