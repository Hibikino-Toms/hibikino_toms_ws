"""Fail at configuration load, before activating any actuator."""
import math


def validate(cfg):
    for section in ('patrol','mechanism','navigation','selection','clusters','arrival','memory'):
        if not isinstance(cfg.get(section),dict):
            raise ValueError(section+' must be a mapping')
        for name,value in cfg[section].items():
            if isinstance(value,(int,float)) and not isinstance(value,bool):
                if not math.isfinite(value) or value<0:
                    raise ValueError(section+'.'+name+' must be finite and nonnegative')
    for section,key in [('patrol','control_rate_hz'),('selection','rate_hz'),('selection','confirm_frames'),
                        ('mechanism','command_lease_sec'),('navigation','odom_timeout_sec')]:
        if cfg[section][key]<=0:
            raise ValueError(section+'.'+key+' must be positive')
    zero_allowed={'exploration_y_m','exploration_z_m','center_weight','confidence_weight',
                  'provisional_penalty','min_ripe_fraction','visited_ttl_sec','failed_ttl_sec'}
    for section in ('patrol','mechanism','navigation','selection','clusters','arrival','memory'):
        for name,value in cfg[section].items():
            if isinstance(value,(int,float)) and not isinstance(value,bool) and name not in zero_allowed and value<=0:
                raise ValueError(section+'.'+name+' must be positive')
    if type(cfg['selection']['confirm_frames']) is not int or cfg['selection']['confirm_frames']<2:
        raise ValueError('confirm_frames must be an integer >=2')
    if not 0<=cfg['selection']['min_ripe_fraction']<=1:
        raise ValueError('min_ripe_fraction must be within 0..1')
    if not cfg['selection']['min_candidate_depth_m']<cfg['selection']['max_candidate_depth_m']:
        raise ValueError('candidate depth range is empty')
    if not 0<cfg['clusters']['center_filter_alpha']<=1:
        raise ValueError('center_filter_alpha must be within (0,1]')
    if not 0<cfg['clusters'].get('tracking_min_confidence',cfg['clusters']['min_confidence'])<=cfg['clusters']['min_confidence']<=1:
        raise ValueError('tracking_min_confidence <= min_confidence <= 1 is required')
    if cfg['mechanism']['command_lease_sec']<2/cfg['patrol']['control_rate_hz']:
        raise ValueError('command lease must allow at least two supervisor ticks')
    nav=cfg['navigation']
    for key in ('action_name','frame_id','input_velocity_topic','output_velocity_topic','odom_topic'):
        if not isinstance(nav[key],str) or not nav[key].strip():
            raise ValueError('navigation.'+key+' must be a nonempty string')
    if nav['input_velocity_topic']==nav['output_velocity_topic']:
        raise ValueError('input and output velocity topics must differ')
    roi=cfg['selection']['roi_ratio']
    if len(roi)!=4 or not 0<=roi[0]<roi[2]<=1 or not 0<=roi[1]<roi[3]<=1:
        raise ValueError('roi_ratio must be normalized left,top,right,bottom')
    if cfg['arrival']['exit_multiplier']<=1:
        raise ValueError('arrival.exit_multiplier must exceed one')
    a=cfg['arrival']
    if not 0<a['z_final_stop_px']<a['z_final_trigger_px']<=a['vertical_px']:
        raise ValueError('final Z stop < trigger <= vertical arrival tolerance is required')
    if type(cfg['selection']['require_ripe']) is not bool:
        raise ValueError('selection.require_ripe must be boolean')
    q=cfg['mechanism']['exploration_joints_deg']
    if len(q)!=3 or not all(math.isfinite(v) for v in q):
        raise ValueError('exploration_joints_deg must contain three finite angles')
    for waypoint in cfg['navigation']['waypoints']:
        if set(waypoint)!={'x','y','yaw'} or not all(math.isfinite(v) for v in waypoint.values()):
            raise ValueError('each waypoint needs finite x,y,yaw')
    for point in cfg.get('simulation',{}).get('targets_camera_m',[]):
        if len(point)!=3 or not all(math.isfinite(v) for v in point) or point[2]<=0:
            raise ValueError('simulation target must be a finite optical XYZ with positive depth')
    return cfg
