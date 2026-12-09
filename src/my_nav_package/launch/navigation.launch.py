import os
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, Shutdown,
)
from launch.conditions import IfCondition, LaunchConfigurationEquals, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from my_nav_package.localization import EMCL2_EXECUTABLE, require_localization_backend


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


def emcl2_launch(nav2_bringup_dir, map_file, params_file, default_params_file):
    return GroupAction(condition=LaunchConfigurationEquals('localization', 'emcl2'), actions=[
        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            output='screen', parameters=[params_file, {
                'yaml_filename': ParameterValue(map_file, value_type=str),
                'use_sim_time': False,
            }],
        ),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_localization', output='screen',
            parameters=[{'autostart': True, 'node_names': ['map_server']}],
        ),
        Node(
            package='emcl2', executable=EMCL2_EXECUTABLE, name='emcl2', output='screen',
            parameters=[default_params_file, params_file, {'require_initial_pose': True}],
            remappings=[('mcl_pose', '/amcl_pose')],
            on_exit=Shutdown(reason='EMCL2 localization exited'),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')),
            launch_arguments={
                'params_file': params_file, 'use_sim_time': 'False', 'use_composition': 'False',
            }.items(),
            condition=UnlessCondition(LaunchConfiguration('localization_only')),
        ),
    ])


def generate_launch_description():
    # パッケージのディレクトリパス
    pkg_share = get_package_share_directory('my_nav_package')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    default_params_file = os.path.join(pkg_share, 'config', 'nav2_params.yaml')

    # --- 引数の設定 ---
    map_file_arg = DeclareLaunchArgument(
        'map',
        # default_value=os.path.join(pkg_share, 'maps', 'maps.yaml'),
        default_value='/home/ylab/hibikino_toms_ws/src/my_nav_package/maps/maps_20261008.yaml',
        description='Full path to map file to load')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Full path to the Nav2, localization and pointcloud-to-scan parameters file')
    use_imu_fusion_arg = DeclareLaunchArgument(
        'use_imu_fusion', default_value='false',
        description='Fuse wheel forward speed with bias-corrected Livox gyro via EKF.')
    imu_fusion_config_arg = DeclareLaunchArgument(
        'imu_fusion_config',
        default_value=os.path.join(pkg_share, 'config', 'imu_fusion.yaml'),
        description='Parameters for the Livox IMU bias corrector and robot_localization EKF.')

    # --- LaunchConfigurationの取得 ---
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_imu_fusion = LaunchConfiguration('use_imu_fusion')
    imu_fusion_config = LaunchConfiguration('imu_fusion_config')
    localization_only = LaunchConfiguration('localization_only')

    # Use the packaged scan settings if a custom Nav2 YAML has no scan section.
    pointcloud_to_laserscan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        remappings=[('cloud_in', '/livox/lidar'),
                    ('scan_out', '/scan')],
        parameters=[default_params_file, params_file],
    )

    nav2_arguments = {'map': map_file, 'params_file': params_file, 'use_sim_time': 'False'}
    amcl_launch = GroupAction(condition=LaunchConfigurationEquals('localization', 'amcl'), actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')),
            launch_arguments=nav2_arguments.items(),
            condition=UnlessCondition(localization_only),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_dir, 'launch', 'localization_launch.py')),
            launch_arguments=dict(nav2_arguments, use_composition='False').items(),
            condition=IfCondition(localization_only),
        ),
    ])

    imu_bias_corrector = Node(
        package='my_nav_package', executable='livox_imu_bias_corrector',
        name='livox_imu_bias_corrector', output='screen',
        parameters=[imu_fusion_config],
        condition=IfCondition(use_imu_fusion),
    )
    ekf_filter = Node(
        package='robot_localization', executable='ekf_node',
        name='ekf_filter_node', output='screen',
        parameters=[imu_fusion_config],
        remappings=[('odometry/filtered', '/odom')],
        condition=IfCondition(use_imu_fusion),
    )

    # tf_odom_to_base = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     name='tf_odom_to_base',
    #     arguments=['--x', '0.0', '--y', '0.0', '--z', '0.0', '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0', '--frame-id', 'odom', '--child-frame-id', 'base_link']
    # )

    # tf_link_to_foot = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     name='tf_link_to_foot',
    #     arguments=['--x', '0.0', '--y', '0.0', '--z', '0.0', '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0', '--frame-id', 'base_link', '--child-frame-id', 'base_footprint']
    # )

    tf_link_to_foot = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_odom_to_base',
        arguments=['--x', '0.0', '--y', '0.0', '--z', '0.0', '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0', '--frame-id', 'base_link', '--child-frame-id', 'base_footprint']
    )

    tf_base_to_livox = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_base_to_livox',
        arguments=['--x', '0.0', '--y', '0.0', '--z', '0.061', '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0', '--frame-id', 'base_footprint', '--child-frame-id', 'livox_frame']
    )

    return LaunchDescription([
        map_file_arg,
        params_file_arg,
        DeclareLaunchArgument(
            'localization', default_value='emcl2', choices=['amcl', 'emcl2'],
            description='Global localization backend.'),
        DeclareLaunchArgument(
            'localization_only', default_value='false',
            description='Start map server and localization without Nav2 motion servers.'),
        use_imu_fusion_arg,
        imu_fusion_config_arg,
        OpaqueFunction(function=check_dependencies),
        tf_link_to_foot,
        tf_base_to_livox,
        pointcloud_to_laserscan_node,
        imu_bias_corrector,
        ekf_filter,
        amcl_launch,
        emcl2_launch(nav2_bringup_dir, map_file, params_file, default_params_file),
    ])
