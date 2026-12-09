"""Start the optional LiDAR guard, with an optional dedicated crawler transport."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cmd_in = LaunchConfiguration('cmd_vel_in')
    cmd_out = LaunchConfiguration('cmd_vel_out')
    start_crawler = IfCondition(LaunchConfiguration('start_crawler'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'cmd_vel_in', default_value='/cmd_vel',
            description='Upstream movement command. Use /cmd_vel_cr for straight patrol.'),
        DeclareLaunchArgument(
            'cmd_vel_out', default_value='/cmd_vel_guarded',
            description='Filtered movement command consumed by the crawler converter.'),
        DeclareLaunchArgument(
            'start_crawler', default_value='false',
            description='Start the converter and serial controller on the guarded path.'),
        Node(
            package='my_nav_package', executable='patrol_obstacle_guard', output='screen',
            parameters=[{
                'cmd_vel_in': ParameterValue(cmd_in, value_type=str),
                'cmd_vel_out': ParameterValue(cmd_out, value_type=str),
            }],
        ),
        Node(
            package='cart_controller_pkg', executable='twist_to_crawler_converter',
            output='screen', remappings=[('/cmd_vel', cmd_out)], condition=start_crawler,
        ),
        Node(
            package='crawler_robot_pkg', executable='crawler_controller_serial',
            output='screen', condition=start_crawler,
        ),
    ])
