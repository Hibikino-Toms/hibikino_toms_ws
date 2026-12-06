"""Pure decisions for patrol/approach, independent of ROS and motor I/O."""
import math
import numpy as np

from vision_pkg.modules.cluster_observer import selection_roi_ratio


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

    def remember_metric(self, point_map, target_id, camera_name, now, result):
        point = np.asarray(point_map, dtype=float)
        if point.shape != (3,) or not np.isfinite(point).all():
            return
        camera_name = str(camera_name)
        if target_id is not None:
            self.items = [
                item for item in self.items
                if not (item.get('camera_name') == camera_name and item.get('target_id') == target_id)
            ]
        self.items.append(dict(metric_map=point.tolist(), target_id=target_id,
                               camera_name=camera_name, time=now, result=result))

    def matched_metric_groups(self, group_points, camera_name, now, radius_m):
        """Match each remembered truss to at most one observed group."""
        self.items = [m for m in self.items if now - m['time'] < self.cfg[
            'visited_ttl_sec' if m['result'] == 'approach_checked' else 'failed_ttl_sec']]
        valid_points = {}
        for group_id, point in group_points.items():
            point = np.asarray(point, dtype=float)
            if point.shape == (3,) and np.isfinite(point).all():
                valid_points[group_id] = point
        matched_groups = set()
        for item in self.items:
            remembered = item.get('metric_map')
            if remembered is None:
                continue
            candidates = []
            for group_id, point in valid_points.items():
                distance = float(np.linalg.norm(point - remembered))
                if distance <= radius_m:
                    same_id = (item.get('camera_name') == str(camera_name)
                               and item.get('target_id') == group_id)
                    candidates.append((distance, not same_id, group_id))
            if candidates:
                matched_groups.add(min(candidates)[2])
        return matched_groups

    def excluded(self, group, base_pose, camera_pose, now):
        self.items=[m for m in self.items if now-m['time']<self.cfg[
            'visited_ttl_sec' if m['result']=='approach_checked' else 'failed_ttl_sec']]
        for item in self.items:
            if item.get('metric_map') is not None:
                continue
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


def match_scout_position(groups_and_points, target_point, radius_m, ambiguity_m):
    """Return a unique, spatially consistent, still-visible D435 group."""
    matches = sorted(
        (float(np.linalg.norm(np.subtract(point, target_point))), i)
        for i, (_, point) in enumerate(groups_and_points)
    )
    if not matches or matches[0][0] > radius_m:
        return None
    if len(matches) > 1 and matches[1][0] - matches[0][0] < ambiguity_m:
        return None
    return groups_and_points[matches[0][1]]


def choose_group(groups, cfg, pixel, width, height, now, memory, base, camera, *,
                 require_metric=False, source='d405'):
    eligible=[]
    left,top,right,bottom=selection_roi_ratio(cfg, source)
    for group in groups:
        u,v=group['center']
        if (group['edge_clipped'] or group.get('merged') or
                not left*width<=u<=right*width or not top*height<=v<=bottom*height or
                not group.get('detection_window_ready') or
                group.get('detection_window_frames', 0)<cfg['detection_min_frames'] or
                group.get('detection_fraction', 0)<cfg['detection_min_fraction'] or
                require_metric and group.get('center_tracking_m') is None or
                cfg['require_ripe'] and group.get('ripe_fraction', 0)<=0):
            continue
        group=dict(group,normalized_center=[u/width,v/height])
        if memory is not None and memory.excluded(group,base,camera,now):
            continue
        distance=math.hypot((u-pixel[0])/width,(v-pixel[1])/height)
        score=cfg['center_weight']*distance+cfg['confidence_weight']*(1-group['confidence'])
        eligible.append((score,group))
    return None if not eligible else min(eligible,key=lambda item:item[0])[1]
