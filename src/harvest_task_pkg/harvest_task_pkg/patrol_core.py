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


class StopApproachLimit:
    """Limit truss attempts in one area using measured base displacement."""
    def __init__(self, config):
        self.max_attempts = config['max_attempts']
        self.minimum_displacement_m = config['minimum_displacement_m']
        self.reset()

    def reset(self):
        self.attempts = 0
        self.origin = None
        self.waiting_for_travel = False
        self.displacement_m = None

    @property
    def reached(self):
        return self.attempts >= self.max_attempts

    def record_attempt(self, position):
        if not self.attempts:
            self.origin = position
        self.attempts += 1

    def record_stop(self, position):
        if self.attempts == 1 and position is not None:
            self.origin = position

    def record_return(self, position):
        if self.reached and not self.waiting_for_travel:
            self.waiting_for_travel = True
            self.origin = position
            self.displacement_m = 0.0 if position is not None else None

    def allows_selection(self, position, *, mobile):
        if not self.attempts or not mobile:
            return not self.reached
        if position is None or (self.reached and not self.waiting_for_travel):
            return not self.reached
        frame, x, y = position
        if self.origin is None or self.origin[0] != frame:
            # Coordinate changes cannot prove that the base has traveled.
            self.origin = position
        self.displacement_m = math.hypot(x - self.origin[1], y - self.origin[2])
        if self.displacement_m + 1e-9 >= self.minimum_displacement_m:
            self.reset()
            return True
        return not self.reached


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


def scout_within_distance(group, cfg):
    limit = cfg.get('d435_max_distance_m')
    if limit is None:
        return True
    distance = group.get('scout_distance_m')
    return type(distance) in (int, float) and 0 < distance < limit


def choose_group(groups, cfg, pixel, width, height, now, memory, base, camera, *,
                 require_metric=False, source='d405'):
    eligible=[]
    left,top,right,bottom=selection_roi_ratio(cfg, source)
    min_fraction=cfg['detection_min_fraction']
    if source=='d435':
        min_fraction=cfg.get('d435_detection_min_fraction', min_fraction)
    for group in groups:
        u,v=group['center']
        center_tracking = group.get('center_tracking_m')
        if (group['edge_clipped'] or group.get('merged') or
                not left*width<=u<=right*width or not top*height<=v<=bottom*height or
                not group.get('detection_window_ready') or
                group.get('detection_window_frames', 0)<cfg['detection_min_frames'] or
                group.get('detection_fraction', 0)<min_fraction or
                require_metric and center_tracking is None or
                source=='d435' and not scout_within_distance(group, cfg) or
                cfg['require_ripe'] and group.get('ripe_fraction', 0)<=0):
            continue
        group=dict(group,normalized_center=[u/width,v/height])
        if memory is not None and memory.excluded(group,base,camera,now):
            continue
        distance=math.hypot((u-pixel[0])/width,(v-pixel[1])/height)
        score=cfg['center_weight']*distance+cfg['confidence_weight']*(1-group['confidence'])
        # D435 targets use the up axis of tracking_base. Image Y also varies
        # with distance from the tilted camera and cannot rank physical height.
        height_priority = center_tracking[2] if source == 'd435' and center_tracking is not None else math.inf
        eligible.append(((height_priority, score),group))
    return None if not eligible else min(eligible,key=lambda item:item[0])[1]


def ripe_fruit_in_d405_roi(scene, cfg):
    """Use individual detections, including members of an edge-clipped group."""
    left, top, right, bottom = selection_roi_ratio(cfg, 'd405')
    width, height = scene['width'], scene['height']
    for group in scene['groups']:
        for fruit in group.get('fruit_observations', ()):
            if (fruit.get('ripeness') or {}).get('status') == 'RIPE':
                u, v = fruit['center']
                if left * width <= u <= right * width and top * height <= v <= bottom * height:
                    return True
    return False


def nearby_ripe_fruit(scene, cfg, reference, excluded_ids, radius_m):
    """Find a visible alternative in the measured vicinity of the original truss."""
    point = np.asarray(reference, dtype=float)
    if point.shape != (3,) or not np.isfinite(point).all():
        return None
    left, top, right, bottom = selection_roi_ratio(cfg, 'd405')
    width, height = scene['width'], scene['height']
    ambiguous = set(scene.get('association_diagnostics', {}).get('ambiguous_fruit_ids', ()))
    candidates = []
    for group in scene['groups']:
        if group.get('edge_clipped'):
            continue
        for fruit in group.get('fruit_observations', ()):
            if (fruit['id'] in excluded_ids or fruit['id'] in ambiguous or
                    (fruit.get('ripeness') or {}).get('status') != 'RIPE'):
                continue
            u, v = fruit['center']
            if not (left * width <= u <= right * width and top * height <= v <= bottom * height):
                continue
            candidate = np.asarray(fruit.get('point_tracking_m'), dtype=float)
            if candidate.shape != (3,) or not np.isfinite(candidate).all():
                continue
            distance = float(np.linalg.norm(candidate - point))
            if distance <= radius_m:
                candidates.append((distance, fruit['id'], group))
    if not candidates:
        return None
    distance, fruit_id, group = min(candidates, key=lambda item: item[:2])
    return dict(group, target_fruit_id=fruit_id), distance
