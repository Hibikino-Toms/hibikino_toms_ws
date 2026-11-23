from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def node(context):
    backend = LaunchConfiguration('backend').perform(context)
    program = LaunchConfiguration('program').perform(context)
    if backend not in ('sim', 'serial') or program not in ('controller', 'check'):
        raise ValueError('backend must be sim/serial; program must be controller/check')
    return [Node(package='y_axis_controller_pkg', executable='y_axis_'+program,
        output='screen', emulate_tty=True,
        parameters=[{'backend': backend, 'config_file': LaunchConfiguration('config_file')}])]


def generate_launch_description():
    default = str(Path(get_package_share_directory('y_axis_controller_pkg'))/'config/y_axis.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='sim'),
        DeclareLaunchArgument('program', default_value='controller'),
        DeclareLaunchArgument('config_file', default_value=default),
        OpaqueFunction(function=node),
    ])
