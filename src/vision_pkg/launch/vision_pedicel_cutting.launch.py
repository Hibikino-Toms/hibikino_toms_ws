"""Fruit-specific cutting handover; separate from legacy harvesting launches."""
from copy import deepcopy
from pathlib import Path
import os
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    from vision_pkg.cutting.config import UniqueLoader, validate
    settings_path = Path(LaunchConfiguration('config_file').perform(context)).expanduser().resolve()
    with settings_path.open(encoding='utf-8') as f:
        extra = yaml.load(f, Loader=UniqueLoader)
    base_path = (settings_path.parent/extra['base_config']).resolve()
    with base_path.open(encoding='utf-8') as f:
        root = yaml.load(f, Loader=UniqueLoader)
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('sim', 'observe', 'hardware'):
        raise ValueError('mode must be sim, observe or hardware')
    root['cutting'] = deepcopy(extra['cutting'])
    if mode == 'sim':
        root['cutting']['calibration'].update(extra['simulation_calibration'])
        root['cutting']['observation_only'] = False
        # Sim fixture has an IN-VIEW opening. It is NOT the physical mount.
        root['cutting']['calibration']['camera_to_opening_optical_m'] = [0., 0., .150]
        root['initial_joints_deg'] = list(root['startup']['demo_joints_deg'])
        root['z_tracking']['sim_initial_position_m'] = .1
        root['z_tracking']['sim_homed'] = True
        root['cutting']['simulation'] = True
        root['cutting']['simulate_severance'] = LaunchConfiguration('simulate_severance').perform(context).lower() == 'true'
    cal = validate(root)
    if mode == 'hardware':
        if root['cutting']['hardware_motion_enabled'] is not True:
            raise ValueError('cutting.hardware_motion_enabled=false: use mode:=observe for camera-only inspection')
        cal.require_motion()  # Happens before any node/port is opened.
        if root['cutting']['observation_only']:
            raise ValueError('set cutting.observation_only=false after calibration')
    root['harvest_cycle']['automatic_sequence'] = False
    root['harvest_cycle']['post_arrival_lift_m'] = 0.
    root['auto_harvest']['serial_exclusive'] = True
    # Resolve relative weights BEFORE writing the temporary combined config.
    from vision_pkg.modules.image_servo import resolve_weights
    root['detector']['weights'] = str(resolve_weights(base_path, root['detector']['weights']))
    root['cutting']['observation_only'] = mode == 'observe'
    fd, temp = tempfile.mkstemp(prefix='pedicel_cut_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(root, f, sort_keys=False)
    def cleanup(context):
        Path(temp).unlink(missing_ok=True)
        return []
    actions = [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)]))]
    show = LaunchConfiguration('show_window').perform(context).lower() == 'true'
    if mode != 'observe':
        backend = 'sim' if mode == 'sim' else LaunchConfiguration('backend').perform(context)
        if backend not in ('sim', 'can_mixed', 'dynamixel') or (mode == 'hardware' and backend == 'sim'):
            raise ValueError('hardware backend must be can_mixed or dynamixel')
        params = dict(root['tracking'], config_file=temp, backend=backend,
                      startup_mode='current' if mode == 'sim' else 'configured',
                      harvest_cycle_enabled=True, require_ee_ready=True, z_tracking_enabled=True)
        actions.extend([
            Node(package='arm_controller_pkg', executable='arm_cut_tracker', parameters=[params], output='screen'),
            Node(package='end_effector_pkg', executable='pedicel_harvest', output='screen', parameters=[{
                'config_file': temp, 'backend': 'sim' if mode == 'sim' else 'serial',
                'keyboard_enabled': True, 'sequenced_z_cycle': False}])])
    actions.append(Node(package='vision_pkg', executable='vision_service_realtime', output='screen', parameters=[{
        'config_file': temp, 'cutting_enabled': True, 'synthetic_camera': mode == 'sim',
        'show_window': show, 'z_tracking_enabled': mode != 'observe', 'harvest_cycle_enabled': mode != 'observe'}]))
    return actions


def generate_launch_description():
    config = str(Path(get_package_share_directory('vision_pkg'))/'config/pedicel_cutting.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=config),
        DeclareLaunchArgument('mode', default_value='sim', description='sim | observe (camera only) | hardware (calibration required)'),
        DeclareLaunchArgument('backend', default_value='can_mixed'),
        DeclareLaunchArgument('show_window', default_value='true'),
        DeclareLaunchArgument('simulate_severance', default_value='false', description='SIM ONLY: inject a visible gap after blade completion'),
        OpaqueFunction(function=start)])
