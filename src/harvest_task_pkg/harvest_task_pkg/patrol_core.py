"""Pure decisions for patrol/approach, independent of ROS and motor I/O."""
import math
import numpy as np


class ArrivalGate:
    def __init__(self, cfg):
        self.cfg, self.since = cfg, None

    def update(self, observation, now, relaxed=False):
        c = self.cfg
        try:
            x,y=observation['pixel_error']
            distance=observation['depth_m']-observation['desired_distance_m']
            scale=c['exit_multiplier'] if relaxed else 1.
            valid=(observation['valid'] and observation.get('depth_control_ready',False)
                and np.isfinite([x,y,distance]).all()
                and abs(x)<=c['horizontal_px']*scale and abs(y)<=c['vertical_px']*scale
                and abs(distance)<=c['distance_m']*scale)
        except (KeyError,TypeError,ValueError):
            valid=False
        self.since = (now if self.since is None else self.since) if valid else None
        return valid and now-self.since>=c['confirm_sec']


class TargetMemory:
    """Local, expiring memories; no guessed camera-to-map calibration.

    Requires a similar camera configuration and a nearby odometric base pose.
    This is intentionally scoped; it cannot identify fruit globally after laps.
    """
    def __init__(self, cfg):
        self.cfg, self.items = cfg, []

    def remember(self, group, base_pose, camera_pose, now, result):
        self.items.append(dict(group=dict(group),base=base_pose,camera=camera_pose,
                               time=now,result=result))

    def excluded(self, group, base_pose, camera_pose, now):
        self.items=[m for m in self.items if now-m['time']<self.cfg[
            'visited_ttl_sec' if m['result']=='approach_checked' else 'failed_ttl_sec']]
        for item in self.items:
            if base_pose is None or item['base'] is None:
                continue
            if np.linalg.norm(np.array(base_pose[:2])-item['base'][:2])>self.cfg['base_radius_m']:
                continue
            yaw=math.atan2(math.sin(base_pose[2]-item['base'][2]),math.cos(base_pose[2]-item['base'][2]))
            if abs(yaw)>self.cfg['base_yaw_rad']:
                continue
            if camera_pose is None or item['camera'] is None:
                continue
            delta=np.array(camera_pose)-item['camera']
            if (np.linalg.norm(delta[:3])>self.cfg['camera_joint_radius_rad'] or
                    np.linalg.norm(delta[3:])>self.cfg['camera_linear_radius_m']):
                continue
            if np.linalg.norm(np.array(group['normalized_center'])-item['group']['normalized_center'])>self.cfg['image_radius_ratio']:
                continue
            old,new=item['group'].get('signature'),group.get('signature')
            if old and new and abs(old[0]-new[0])>1:
                continue
            if old and new and old[1] is not None and new[1] is not None and abs(old[1]-new[1])>.25:
                continue
            return True
        return False


def choose_group(groups, cfg, pixel, width, height, now, memory, base, camera):
    eligible=[]
    left,top,right,bottom=cfg['roi_ratio']
    for group in groups:
        u,v=group['center']
        if (group['edge_clipped'] or group.get('merged') or
                not left*width<=u<=right*width or not top*height<=v<=bottom*height or
                now-group['first']<cfg['confirm_sec'] or group['frames']<cfg['confirm_frames'] or
                cfg['require_ripe'] and group['ripe_fraction']<cfg['min_ripe_fraction']):
            continue
        group=dict(group,normalized_center=[u/width,v/height])
        if memory.excluded(group,base,camera,now):
            continue
        distance=math.hypot((u-pixel[0])/width,(v-pixel[1])/height)
        depth=group.get('depth_m')
        # Coarse depth admissibility is not a full reachability/collision claim.
        if depth is not None and not cfg['min_candidate_depth_m']<=depth<=cfg['max_candidate_depth_m']:
            continue
        score=cfg['center_weight']*distance+cfg['confidence_weight']*(1-group['confidence'])
        score+=cfg['provisional_penalty']*(group['grouping']=='provisional_visual_group')
        eligible.append((score,group))
    return None if not eligible else min(eligible,key=lambda item:item[0])[1]
