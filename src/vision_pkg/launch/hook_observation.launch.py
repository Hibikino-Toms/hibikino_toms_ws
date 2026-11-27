"""Read-only hook inspection. Starts no arm, stage, EE, navigation or camera driver."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share=Path(get_package_share_directory('vision_pkg'))
    arguments=[DeclareLaunchArgument('config_file',default_value=str(share/'config/hook_observation.yaml')),
        DeclareLaunchArgument('source',default_value='dataset',description='dataset / camera (standalone read-only) / ros (share existing D405)'),
        DeclareLaunchArgument('dataset',default_value=''),
        DeclareLaunchArgument('show_window',default_value='true'),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('rviz_fixed_frame',default_value='auto'),
        DeclareLaunchArgument('fixed_frame',default_value='hook_map'),
        DeclareLaunchArgument('allow_camera_local',default_value='true'),
        DeclareLaunchArgument('save_directory',default_value=''),
        DeclareLaunchArgument('use_detector',default_value='false'),
        DeclareLaunchArgument('selection_pixel',default_value='',description='Explicit u,v selection for saved dataset replay only'),
        DeclareLaunchArgument('use_sim_time',default_value='false')]
    params={k:ParameterValue(LaunchConfiguration(k),value_type=str) for k in
            ('config_file','source','dataset','fixed_frame','save_directory','selection_pixel')}
    params.update({k:ParameterValue(LaunchConfiguration(k),value_type=bool)
        for k in ('show_window','allow_camera_local','use_sim_time','use_detector')})
    def rviz_nodes(context):
        frame=LaunchConfiguration('rviz_fixed_frame').perform(context)
        if frame=='auto':
            frame=('d405_color_optical' if LaunchConfiguration('source').perform(context)=='camera'
                   else LaunchConfiguration('fixed_frame').perform(context))
        return [Node(package='rviz2',executable='rviz2',condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d',str(share/'rviz/hook_observation.rviz'),'-f',frame],
            parameters=[{'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}])]
    return LaunchDescription(arguments+[
        Node(package='vision_pkg',executable='hook_observer',output='screen',parameters=[params]),
        OpaqueFunction(function=rviz_nodes)])
