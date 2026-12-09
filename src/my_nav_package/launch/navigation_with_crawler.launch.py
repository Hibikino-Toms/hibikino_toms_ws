"""Start Nav2, the crawler base, the MID360 driver, and RViz."""

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from my_nav_package.localization import require_localization_backend


def check_dependencies(context):
    require_localization_backend(LaunchConfiguration('localization').perform(context))
    enabled = LaunchConfiguration('use_imu_fusion').perform(context).lower()
    if enabled not in ('true', 'false'):
        raise ValueError('use_imu_fusion must be true or false')
    if enabled == 'true':
        try:
            get_package_share_directory('robot_localization')
        except PackageNotFoundError as exc:
            raise RuntimeError(
                'IMU fusion requires ros-humble-robot-localization; install it and source ROS.') from exc
    return []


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
        DeclareLaunchArgument(
            'start_rviz', default_value='true', description='Start the standard Nav2 RViz view.'),
        DeclareLaunchArgument(
            'localization', default_value='emcl2', choices=['amcl', 'emcl2'],
            description='Global localization backend.'),
        DeclareLaunchArgument(
            'localization_only', default_value='false',
            description='Load the map and localize without starting Nav2 motion servers.'),
        DeclareLaunchArgument(
            'cmd_vel_topic', default_value='/cmd_vel',
            description='Twist input topic for the crawler converter.'),
        DeclareLaunchArgument(
            'use_imu_fusion', default_value='false',
            description='Use Livox gyro fused with crawler odometry for Nav2.'),
        DeclareLaunchArgument(
            'imu_fusion_config',
            default_value=PathJoinSubstitution([nav_share, 'config', 'imu_fusion.yaml']),
            description='Bias corrector and EKF parameters.'),
        OpaqueFunction(function=check_dependencies),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                nav_share, 'launch', 'patrol_lidar.launch.py',
            ])),
            condition=IfCondition(LaunchConfiguration('start_lidar')),
        ),
        # Nav2's velocity smoother publishes the final Twist on /cmd_vel.
        Node(
            package='cart_controller_pkg', executable='twist_to_crawler_converter',
            output='screen', remappings=[('/cmd_vel', LaunchConfiguration('cmd_vel_topic'))],
        ),
        Node(
            package='crawler_robot_pkg', executable='crawler_controller_serial',
            output='screen', condition=UnlessCondition(LaunchConfiguration('use_imu_fusion')),
        ),
        Node(
            package='crawler_robot_pkg', executable='crawler_controller_serial',
            output='screen', parameters=[dict(
                odom_topic='/wheel/odom', publish_odom_tf=False,
                odom_linear_velocity_variance=0.0016,
                odom_angular_velocity_variance=0.04,
            )], condition=IfCondition(LaunchConfiguration('use_imu_fusion')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                nav_share, 'launch', 'navigation.launch.py',
            ])),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('params_file'),
                'localization': LaunchConfiguration('localization'),
                'localization_only': LaunchConfiguration('localization_only'),
                'use_imu_fusion': LaunchConfiguration('use_imu_fusion'),
                'imu_fusion_config': LaunchConfiguration('imu_fusion_config'),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('nav2_bringup'), 'launch', 'rviz_launch.py',
            ])),
            condition=IfCondition(LaunchConfiguration('start_rviz')),
        ),
    ])
