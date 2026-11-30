from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([
        FindPackageShare("arm_controller_pkg"), "config", "xy_robot_config.yaml"
    ])
    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=config),
        DeclareLaunchArgument("rate_hz", default_value="2.0"),
        Node(
            package="arm_controller_pkg",
            executable="arm_joint_monitor",
            name="arm_joint_monitor",
            output="screen",
            parameters=[{
                "config_file": LaunchConfiguration("config_file"),
                "rate_hz": LaunchConfiguration("rate_hz"),
            }],
        ),
    ])
