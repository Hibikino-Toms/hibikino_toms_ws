"""Fail at configuration load, before activating any actuator."""
import math
from vision_pkg.modules.cluster_observer import selection_roi_ratio
from .patrol_recovery import DEFAULTS
from .straight_patrol import command_floor, parse_start_direction


def validate(cfg):
    for section in ('patrol','mechanism','navigation','selection','clusters','arrival','memory'):
        if not isinstance(cfg.get(section),dict):
            raise ValueError(section+' must be a mapping')
        for name,value in cfg[section].items():
            if isinstance(value,(int,float)) and not isinstance(value,bool):
                if not math.isfinite(value) or value<0:
                    raise ValueError(section+'.'+name+' must be finite and nonnegative')
    patrol=cfg['patrol']
    patrol.setdefault('exploration_correction_enabled',True)
    patrol.setdefault('exploration_correction_confirm_sec',1.0)
    patrol.setdefault('exploration_correction_max_attempts',3)
    if type(patrol['exploration_correction_enabled']) is not bool:
        raise ValueError('exploration_correction_enabled must be boolean')
    confirm=patrol['exploration_correction_confirm_sec']
    if (isinstance(confirm,bool) or not isinstance(confirm,(int,float)) or not math.isfinite(confirm)
            or not 0<confirm<=patrol['settle_timeout_sec']):
        raise ValueError('exploration_correction_confirm_sec must be positive and <= settle_timeout_sec')
    if type(patrol['exploration_correction_max_attempts']) is not int or patrol['exploration_correction_max_attempts']<1:
        raise ValueError('exploration_correction_max_attempts must be an integer >=1')
    scout=cfg.setdefault('scout_camera',{'enabled':False})
    if not isinstance(scout,dict):
        raise ValueError('scout_camera must be a mapping')
    scout.setdefault('enabled',False)
    if type(scout['enabled']) is not bool:
        raise ValueError('scout_camera.enabled must be boolean')
    if type(scout.get('d405_z_search_enabled',False)) is not bool:
        raise ValueError('scout_camera.d405_z_search_enabled must be boolean')
    if scout['enabled']:
        if not str(scout.get('serial_number','')).strip():
            raise ValueError('scout_camera.serial_number is required when enabled')
        for key in ('width','height','fps'):
            if type(scout.get(key)) is not int or scout[key]<=0:
                raise ValueError('scout_camera.'+key+' must be a positive integer')
        for key in ('inference_rate_hz',
                    'frame_timeout_sec','d405_standoff_xy_m',
                    'd405_acquire_timeout_sec','coarse_timeout_sec'):
            value=float(scout.get(key,float('nan')))
            if not math.isfinite(value) or value<=0:
                raise ValueError('scout_camera.'+key+' must be positive and finite')
        for key in ('d405_height_above_target_m','mount_yaw_deg','mount_pitch_down_deg'):
            value=float(scout.get(key,float('nan')))
            if not math.isfinite(value):
                raise ValueError('scout_camera.'+key+' must be finite')
        for key in ('coarse_z_speed_m_s','d405_z_search_speed_m_s'):
            if key in scout:
                value=scout[key]
                if type(value) not in (int,float) or not 0.0005<=value<=0.05:
                    raise ValueError('scout_camera.'+key+' must be within 0.0005..0.05 m/s')
        if 'd405_acquire_window_sec' in scout:
            value=scout['d405_acquire_window_sec']
            if type(value) not in (int,float) or not 0.5<=value<=5.0:
                raise ValueError('scout_camera.d405_acquire_window_sec must be within 0.5..5s')
        if 'd405_acquire_min_frames' in scout:
            value=scout['d405_acquire_min_frames']
            if type(value) is not int or value<3:
                raise ValueError('scout_camera.d405_acquire_min_frames must be >= 3')
        translation=scout.get('mount_translation_tracking_m')
        if (not isinstance(translation,list) or len(translation)!=3 or
                not all(math.isfinite(float(v)) for v in translation)):
            raise ValueError('scout_camera.mount_translation_tracking_m must be finite XYZ')
        if type(scout.get('moves_with_y_stage')) is not bool:
            raise ValueError('scout_camera.moves_with_y_stage must be boolean')
    recovery=cfg.setdefault('recovery',{})
    if not isinstance(recovery,dict):
        raise ValueError('recovery must be a mapping')
    for key,default in DEFAULTS.items():
        recovery.setdefault(key,default)
        value=recovery[key]
        if isinstance(default,bool):
            if type(value) is not bool:
                raise ValueError('recovery.'+key+' must be boolean')
        elif (isinstance(value,bool) or not isinstance(value,(int,float)) or
              not math.isfinite(value) or value<=0 or isinstance(default,int) and type(value) is not int):
            raise ValueError('invalid recovery.'+key)
    if (recovery['fresh_samples']<2 or recovery['max_attempts']>10 or
            not 0.05<=recovery['observation_max_age_sec']<=0.5 or
            not 0.02<=recovery['pose_sync_tolerance_sec']<=0.25 or
            recovery['stable_sec']>=recovery['wait_timeout_sec'] or
            recovery['target_reacquire_sec']>=recovery['wait_timeout_sec']):
        raise ValueError('inconsistent recovery freshness, retry or timing bounds')
    selection = cfg['selection']
    stop_limit = selection.get('stop_approach_limit')
    if stop_limit is not None:
        if (not isinstance(stop_limit, dict) or type(stop_limit.get('max_attempts')) is not int
                or stop_limit['max_attempts'] < 1):
            raise ValueError('selection.stop_approach_limit.max_attempts must be a positive integer')
        distance = stop_limit.get('minimum_displacement_m')
        if type(distance) not in (int, float) or not math.isfinite(distance) or distance <= 0:
            raise ValueError('selection.stop_approach_limit.minimum_displacement_m must be finite and positive')
    retarget = selection.get('d405_retarget')
    if retarget is not None:
        if not isinstance(retarget, dict) or type(retarget.get('enabled')) is not bool:
            raise ValueError('selection.d405_retarget requires a boolean enabled')
        for key, limit in (('after_hold_sec', recovery['target_reacquire_sec']), ('radius_m', .20)):
            value = retarget.get(key)
            if type(value) not in (int, float) or not 0 < value < limit:
                raise ValueError('selection.d405_retarget.' + key + ' must be positive and below ' + str(limit))
        if type(retarget.get('max_switches')) is not int or not 1 <= retarget['max_switches'] <= 5:
            raise ValueError('selection.d405_retarget.max_switches must be an integer from 1 to 5')
    for key, default in (('detection_window_sec', 2.0), ('detection_min_frames', 6),
                         ('detection_min_fraction', 0.60)):
        value = selection.setdefault(key, default)
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError('selection.' + key + ' must be finite and positive')
    if type(selection['detection_min_frames']) is not int or selection['detection_min_frames'] < 2:
        raise ValueError('detection_min_frames must be an integer >=2')
    if selection['detection_min_fraction'] > 1:
        raise ValueError('detection_min_fraction must be within (0,1]')
    if 'd435_detection_min_fraction' in selection:
        value = selection['d435_detection_min_fraction']
        if type(value) not in (int, float) or not 0 < value <= 1:
            raise ValueError('selection.d435_detection_min_fraction must be within (0,1]')
    if 'd435_max_distance_m' in selection:
        value = selection['d435_max_distance_m']
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError('selection.d435_max_distance_m must be finite and positive')
    for section,key in [('patrol','control_rate_hz'),('selection','rate_hz'),
                        ('mechanism','command_lease_sec'),('navigation','odom_timeout_sec')]:
        if cfg[section][key]<=0:
            raise ValueError(section+'.'+key+' must be positive')
    zero_allowed={'exploration_y_m','exploration_z_m','center_weight','confidence_weight',
                  'settle_exit_confirm_sec',
                  'provisional_penalty','min_ripe_fraction','visited_ttl_sec','failed_ttl_sec'}
    for section in ('patrol','mechanism','navigation','selection','clusters','arrival','memory'):
        for name,value in cfg[section].items():
            if isinstance(value,(int,float)) and not isinstance(value,bool) and name not in zero_allowed and value<=0:
                raise ValueError(section+'.'+name+' must be positive')
    if not 0<cfg['clusters']['center_filter_alpha']<=1:
        raise ValueError('center_filter_alpha must be within (0,1]')
    if not 0<cfg['clusters'].get('tracking_min_confidence',cfg['clusters']['min_confidence'])<=cfg['clusters']['min_confidence']<=1:
        raise ValueError('tracking_min_confidence <= min_confidence <= 1 is required')
    if cfg['mechanism']['command_lease_sec']<2/cfg['patrol']['control_rate_hz']:
        raise ValueError('command lease must allow at least two supervisor ticks')
    mount_yaw=scout.get('tracking_forward_yaw_in_base_deg',0.0)
    if (not isinstance(mount_yaw,(int,float)) or isinstance(mount_yaw,bool)
            or not math.isfinite(mount_yaw) or abs(mount_yaw)>180.0):
        raise ValueError('scout_camera.tracking_forward_yaw_in_base_deg must be within ±180°')
    nav=cfg['navigation']
    if type(recovery.get('mission_lease_recovery',False)) is not bool:
        raise ValueError('recovery.mission_lease_recovery must be boolean')
    for settings,key in (
            (recovery,'grab_wait_timeout_sec'),
            (recovery,'dxl_feedback_fault_sec'),
            (nav,'grab_hold_displacement_m'),(nav,'grab_hold_yaw_deg'),
            (nav,'grab_hold_linear_m_s'),(nav,'grab_hold_angular_rad_s')):
        if key in settings:
            value=settings[key]
            if type(value) not in (int,float) or not math.isfinite(value) or value<=0:
                raise ValueError(key+' must be finite and positive')
    if 'straight_patrol' in nav:
        straight=nav['straight_patrol']
        if not isinstance(straight,dict):
            raise ValueError('navigation.straight_patrol must be a mapping')
        for name in ('min_forward_command_m_s', 'min_reverse_command_m_s'):
            if name in straight:
                command_floor(str(straight[name]), name)
        if 'start_direction' in straight:
            parse_start_direction(straight['start_direction'])
    for key in ('action_name','frame_id','input_velocity_topic','output_velocity_topic','odom_topic'):
        if not isinstance(nav[key],str) or not nav[key].strip():
            raise ValueError('navigation.'+key+' must be a nonempty string')
    if nav['input_velocity_topic']==nav['output_velocity_topic']:
        raise ValueError('input and output velocity topics must differ')
    selection_roi_ratio(selection, 'd405')
    if scout['enabled'] or 'd435_roi_ratio' in selection:
        selection_roi_ratio(selection, 'd435')
    if cfg['arrival']['exit_multiplier']<=1:
        raise ValueError('arrival.exit_multiplier must exceed one')
    a=cfg['arrival']
    settle_exit=a.get('settle_exit_confirm_sec',0.)
    if type(settle_exit) not in (int,float) or not 0<=settle_exit<=patrol['settle_timeout_sec']:
        raise ValueError('arrival.settle_exit_confirm_sec must be within the settling timeout')
    if not 0<a['z_final_stop_px']<a['z_final_trigger_px']<=a['vertical_px']:
        raise ValueError('final Z stop < trigger <= vertical arrival tolerance is required')
    if type(cfg['selection']['require_ripe']) is not bool:
        raise ValueError('selection.require_ripe must be boolean')
    if scout['enabled'] and scout['inference_rate_hz']*selection['detection_window_sec'] < selection['detection_min_frames']:
        raise ValueError('scout inference rate cannot provide selection.detection_min_frames within detection_window_sec')
    q=cfg['mechanism']['exploration_joints_deg']
    if len(q)!=3 or not all(math.isfinite(v) for v in q):
        raise ValueError('exploration_joints_deg must contain three finite angles')
    for waypoint in cfg['navigation']['waypoints']:
        if set(waypoint)!={'x','y','yaw'} or not all(math.isfinite(v) for v in waypoint.values()):
            raise ValueError('each waypoint needs finite x,y,yaw')
    for point in cfg.get('simulation',{}).get('targets_camera_m',[]):
        if len(point)!=3 or not all(math.isfinite(v) for v in point) or point[2]<=0:
            raise ValueError('simulation target must be a finite optical XYZ with positive depth')
    hook=cfg.get('hook_observation')
    if hook is not None:
        if not isinstance(hook,dict):
            raise ValueError('hook_observation must be a mapping')
        for key in ('capture_sec','sample_interval_sec','consensus_radius_m','minimum_fraction',
                    'capture_wait_timeout_sec','minimum_view_distance_m','maximum_view_distance_m',
                    'maximum_view_displacement_m','camera_height_above_j3_m','view_velocity_rad_s','view_acceleration_rad_s2',
                    'view_segment_min_sec','view_timeout_sec'):
            if not isinstance(hook.get(key),(int,float)) or not math.isfinite(hook[key]) or hook[key]<=0:
                raise ValueError('hook_observation.'+key+' must be finite and positive')
        if type(hook.get('minimum_samples')) is not int or hook['minimum_samples']<3:
            raise ValueError('hook minimum_samples must be an integer >=3')
        if ((hook['minimum_samples']-1)*hook['sample_interval_sec']>=hook['capture_sec']
                or hook['minimum_fraction']>1 or hook['minimum_view_distance_m']>=hook['maximum_view_distance_m']):
            raise ValueError('inconsistent hook capture/consensus/range settings')
        if hook.get('angles_deg') != [0.,20.,-20.]:
            raise ValueError('hook observation sequence must be [0,20,-20] degrees')
        if type(hook.get('multiview_fragment_fusion')) is not bool:
            raise ValueError('hook multiview_fragment_fusion must be boolean')
        if not isinstance(hook.get('record_directory'),str) or not hook['record_directory'].startswith('/'):
            raise ValueError('hook record_directory must be an absolute path under the workspace')
    return cfg
