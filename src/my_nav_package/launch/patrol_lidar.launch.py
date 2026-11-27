"""MID360 PointCloud2 transport only; patrol owns the RViz configuration.

Do not depend on the vendor's installed rviz_MID360 launch/config, which can
differ from the source checkout. Existing mapping launches remain independent.
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share=Path(get_package_share_directory('livox_ros_driver2'))
    return LaunchDescription([
        DeclareLaunchArgument('lidar_config',default_value=str(share/'config/MID360_config.json')),
        Node(package='livox_ros_driver2',executable='livox_ros_driver2_node',
             name='livox_lidar_publisher',output='screen',parameters=[dict(
                 xfer_format=0,multi_topic=0,data_src=0,publish_freq=10.0,
                 output_data_type=0,frame_id='livox_frame',
                 lvx_file_path='/home/livox/livox_test.lvx',
                 user_config_path=LaunchConfiguration('lidar_config'),
                 cmdline_input_bd_code='livox0000000001')])])
