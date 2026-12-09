"""Conservative visual fruit groups. A visual group is not botanical proof.

Fruit tracks are matched one-to-one. Groups use scale-normalised proximity,
with optional depth coherence for an already selected target. Once selected,
the original fruit-track IDs are the lock: neighboring groups may merge in the
image grouping without replacing or invalidating those anchor tracks.
"""
import math
import uuid
from collections import Counter, deque
import numpy as np


def selection_roi_ratio(selection, source):
    """Read the camera-specific rectangle, with the legacy shared ROI as fallback."""
    key = f"{source}_roi_ratio"
    if key not in selection and "roi_ratio" in selection:
        key = "roi_ratio"
    roi = selection.get(key)
    if (not isinstance(roi, (list, tuple)) or len(roi) != 4
            or any(type(value) not in (int, float) for value in roi)
            or not (0 <= roi[0] < roi[2] <= 1 and 0 <= roi[1] < roi[3] <= 1)):
        raise ValueError(f"selection.{key} must be normalized left,top,right,bottom")
    return roi


class ClusterObserver:
    def __init__(self, cfg, width, height, *, detection_window_sec=2.0,
                 prefer_recent_tracks=False, allow_vertical_clipping=False,
                 locked_reacquire_sec=0.0):
        self.cfg, self.width, self.height = cfg, width, height
        self.epoch = uuid.uuid4().hex
        self.fruits, self.groups = {}, {}
        self.group_history = {}
        self.next_fruit = self.next_group = 0
        self.locked = None
        self.last_stamp = 0.
        self.detection_window_sec = float(detection_window_sec)
        self.prefer_recent_tracks = prefer_recent_tracks
        self.allow_vertical_clipping = allow_vertical_clipping
        self.locked_reacquire_sec = float(locked_reacquire_sec)
        self.detection_frames = deque()
        self.detection_window_started = None
        self.reason = 'observing'
        self.association_diagnostics = {}
        for key in ('fruit_gate_px', 'fruit_lost_sec', 'group_distance_diameters',
                    'depth_coherence_m', 'center_filter_alpha', 'max_center_step_px'):
            if not math.isfinite(float(cfg[key])) or cfg[key] <= 0:
                raise ValueError('invalid clusters.'+key)
        for key, default in (('fruit_gate_m', .10), ('association_ambiguity_m', .012),
                             ('association_ambiguity_px', 5.0)):
            value=float(cfg.get(key,default))
            if not math.isfinite(value) or value<=0:
                raise ValueError('invalid clusters.'+key)
        if not 0 < cfg['center_filter_alpha'] <= 1:
            raise ValueError('center_filter_alpha must be within (0,1]')

    def _edge_clipped(self, box):
        margin = self.cfg['edge_margin_px']
        return (box[0] < margin or box[2] > self.width - margin or
                (not self.allow_vertical_clipping and
                 (box[1] < margin or box[3] > self.height - margin)))

    def _recover_metric_anchors(self, detections, previous, assigned, ambiguous, anchors, stamp):
        """Let a locked fruit reclaim a new image ID after a clear 3-D match."""
        recovered = []
        gate = float(self.cfg.get('fruit_gate_m', .10))
        margin = self.cfg.get('association_ambiguity_m', .012)
        for ident in sorted(anchors - set(assigned.values())):
            old = previous.get(ident)
            last_metric = old.get('last_metric') if old else None
            if last_metric is None or stamp - last_metric[0] > self.locked_reacquire_sec:
                continue
            _, point = last_metric
            candidates = []
            for index, det in enumerate(detections):
                owner = assigned.get(index)
                if owner in anchors or (owner is not None and previous[owner]['first'] <= old['stamp']):
                    continue  # Leave other established fruits with their existing tracks.
                current = self._metric_point(det)
                if current is None or not .4 <= self._area(det)/self._area(old['det']) <= 2.5:
                    continue
                distance = float(np.linalg.norm(current - point))
                if distance <= gate:
                    candidates.append((distance, index))
            candidates.sort()
            if not candidates or (len(candidates) > 1 and candidates[1][0] - candidates[0][0] < margin):
                continue
            _, index = candidates[0]
            # If two locked fruits could claim this observation, wait for a clearer view.
            current = self._metric_point(detections[index])
            rivals = [self._metric_point(previous[i]['det']) for i in anchors - {ident} if i in previous]
            if any(p is not None and np.linalg.norm(current - p) < candidates[0][0] + margin for p in rivals):
                continue
            assigned[index] = ident
            ambiguous.discard(ident)
            recovered.append(ident)
        return recovered

    def lock(self, group_id, fruit_id=None):
        g = self.groups.get(group_id, self.group_history.get(group_id))
        if g is None or self.last_stamp-g['stamp']>self.cfg['fruit_lost_sec']:
            return False
        if fruit_id is not None and fruit_id not in g['members']:
            return False
        self.detection_frames.clear()
        self.detection_window_started = None
        anchors = set(g['members']) if fruit_id is None else {fruit_id}
        center = g['center']
        if fruit_id is not None:
            center = next(f['center'] for f in g['fruit_observations'] if f['id'] == fruit_id)
        self.locked = dict(id=group_id, anchors=anchors, center=np.array(center), last_seen=g['stamp'])
        return True

    def unlock(self):
        self.locked = None

    def update(self, detections, stamp, *, use_depth=True):
        if not math.isfinite(stamp) or stamp <= self.last_stamp:
            self.reason = 'stale_cluster_frame'
            return [], None
        previous_stamp, self.last_stamp = self.last_stamp, stamp
        raw_count = len(detections)
        accepted, rejected = [], []
        for index, detection in enumerate(detections):
            reason = self._invalid_reason(detection, use_depth=use_depth)
            if reason is None:
                accepted.append(detection)
            else:
                rejected.append(dict(index=index, reason=reason))
        detections = accepted
        lost_sec = self.cfg['fruit_lost_sec']
        retained = max(lost_sec, self.locked_reacquire_sec)
        anchors = self.locked['anchors'] if self.locked else set()
        previous = {i: f for i, f in self.fruits.items()
                    if stamp-f['stamp'] <= (retained if i in anchors else lost_sec)}
        pairs = []
        metric_gate=float(self.cfg.get('fruit_gate_m',.10))
        for index, det in enumerate(detections):
            area = self._area(det)
            metric_candidates=[]
            pixel_candidates=[]
            det_point=self._metric_point(det)
            for ident, old in previous.items():
                if stamp-old['stamp'] > lost_sec:
                    continue  # A retained ID can only be recovered using 3-D evidence.
                ratio = area/self._area(old['det'])
                pixel_distance = float(np.linalg.norm(
                    np.array(det['center'])-old['det']['center']))
                if not .4 <= ratio <= 2.5:
                    continue
                old_point=self._metric_point(old['det'])
                if det_point is not None and old_point is not None:
                    metric_distance=float(np.linalg.norm(det_point-old_point))
                    if metric_distance<=metric_gate:
                        metric_candidates.append((metric_distance,index,ident,True))
                        continue
                    if self.locked_reacquire_sec and ident in anchors:
                        continue  # Do not use image proximity to contradict a metric match.
                if pixel_distance<=self.cfg['fruit_gate_px']:
                    pixel_candidates.append((pixel_distance,index,ident,False))
            # D435 fruit coordinates are transformed into the stationary
            # tracking frame, including the measured Y-stage displacement.
            # Prefer that metric association when available; retain pixel
            # matching as a fallback for missing/noisy depth.
            if self.prefer_recent_tracks:
                # During patrol the camera is moving. A position left by a
                # stale track must not compete with a match in the last image.
                recent_metric = [p for p in metric_candidates if previous[p[2]]['stamp'] == previous_stamp]
                recent_pixel = [p for p in pixel_candidates if previous[p[2]]['stamp'] == previous_stamp]
                pairs.extend(recent_metric or recent_pixel or metric_candidates or pixel_candidates)
            else:
                pairs.extend(metric_candidates or pixel_candidates)
        used, assigned, ambiguous = set(), {}, set()
        # Close alternatives to either endpoint are ambiguous, not identity swaps.
        ambiguity_px=float(self.cfg.get('association_ambiguity_px',5.0))
        ambiguity_m=float(self.cfg.get('association_ambiguity_m',.012))
        for distance, index, ident, metric in sorted(pairs,
                key=lambda p:(not p[3],p[0],p[1],p[2])):
            if index in assigned or ident in used:
                continue
            rivals = [p[0] for p in pairs if p[1] == index and p[2] != ident and
                      p[2] not in used and p[3]==metric]
            reverse = [p[0] for p in pairs if p[2] == ident and p[1] != index and
                       p[1] not in assigned and p[3]==metric]
            margin=ambiguity_m if metric else ambiguity_px
            if any(abs(value-distance) < margin for value in rivals+reverse):
                ambiguous.add(ident)
                continue
            assigned[index]=ident
            used.add(ident)
        recovered = []
        if self.locked_reacquire_sec and anchors:
            recovered = self._recover_metric_anchors(detections, previous, assigned, ambiguous, anchors, stamp)
        visible = {}
        for index, det in enumerate(detections):
            ident = assigned.get(index)
            if ident is None:
                self.next_fruit += 1
                ident = self.next_fruit
            det['fruit_id']=ident
            old = previous.get(ident)
            visible[ident] = dict(det=det, stamp=stamp,
                first=stamp if old is None else old['first'],
                frames=1 if old is None else old['frames']+1)
            if self.locked_reacquire_sec:
                point = self._metric_point(det)
                if point is not None:
                    visible[ident]['last_metric'] = (stamp, point)
                elif old and 'last_metric' in old:
                    visible[ident]['last_metric'] = old['last_metric']
        self.fruits = dict(previous)
        self.fruits.update(visible)
        self.association_diagnostics = dict(raw_count=raw_count,accepted_count=len(detections),
            rejected=rejected,ambiguous_fruit_ids=sorted(ambiguous),visible_fruit_ids=sorted(visible),
            locked_anchor_ids=[] if self.locked is None else sorted(self.locked['anchors']),
            metric_association_count=sum(
                1 for _,index,ident,metric in pairs if metric and assigned.get(index)==ident),
            recovered_anchor_ids=recovered)
        # Local neighbors plus a bounded complete group diameter: a compact
        # six-fruit truss can span more than one adjacent-fruit spacing, while
        # a chain of distant detections cannot grow without bound.
        components = []
        for ident in sorted(visible):
            fits = [c for c in components if
                any(self._connected(visible[ident]['det'],visible[j]['det'],use_depth=use_depth) for j in c) and
                all(self._connected(visible[ident]['det'],visible[j]['det'],whole_group=True,use_depth=use_depth) for j in c)]
            if len(fits) == 1:
                fits[0].add(ident)
            else:
                components.append({ident})
        old_groups = {i:g for i,g in self.group_history.items()
                      if stamp-g['stamp']<=self.cfg['fruit_lost_sec']}
        groups = {}
        for members in components:
            overlaps = [(len(members & set(g['members'])), i) for i, g in old_groups.items()
                        if members & set(g['members'])]
            if self.prefer_recent_tracks:
                # A merge needs distinct groups in the preceding image.
                # Missing historical groups are useful only for ID recovery.
                recent_groups = [(count, i) for count, i in overlaps if i in self.groups]
                merged = len(recent_groups) > 1
                overlaps = recent_groups or overlaps
            else:
                merged = len(overlaps) > 1
            best = max(overlaps, default=(0, None))[1]
            if best is None or best in groups:
                self.next_group += 1
                ident = self.next_group
            else:
                ident = best
            items = [visible[i]['det'] for i in members]
            center = np.mean([d['center'] for d in items], axis=0)
            depths = [float(d['depth_m']) for d in items if use_depth and d.get('depth_m') is not None]
            boxes = np.array([d['box'] for d in items])
            box = [float(boxes[:,0].min()),float(boxes[:,1].min()),
                   float(boxes[:,2].max()),float(boxes[:,3].max())]
            prior = old_groups.get(ident)
            group = dict(id=ident, members=sorted(members), center=center.tolist(), box=box,
                stamp=stamp, first=stamp if prior is None else prior['first'],
                frames=1 if prior is None else prior['frames']+1,
                confidence=float(np.mean([d['confidence'] for d in items])),
                depth_m=None if not depths else float(min(depths)),
                depth_source='nearest_valid_fruit_mask' if depths else 'unavailable',
                grouping=('image_only_group' if not use_depth else
                          'depth_supported_visual_group' if len(depths)==len(items) else 'provisional_visual_group'),
                botanical_connection_verified=False,
                ripe_fraction=sum(d.get('ripeness',{}).get('status')=='RIPE' for d in items)/len(items),
                edge_clipped=self._edge_clipped(box),
                merged=merged, signature=self._signature(items))
            group['fruit_observations']=[dict(id=i,center=list(map(float,visible[i]['det']['center'])),
                center_source=visible[i]['det'].get('center_source','bbox'),
                depth_m=visible[i]['det'].get('depth_m'),
                depth_diagnostics=visible[i]['det'].get('depth_diagnostics'),
                point_tracking_m=visible[i]['det'].get('point_tracking_m'),
                ripeness=visible[i]['det'].get('ripeness')) for i in sorted(members)]
            metric_points=[np.asarray(visible[i]['det']['point_tracking_m'],float)
                for i in members if visible[i]['det'].get('point_tracking_m') is not None]
            if metric_points:
                group['center_tracking_m']=np.median(np.stack(metric_points),axis=0).tolist()
                group['metric_fruit_count']=len(metric_points)
            else:
                group['center_tracking_m']=None
                group['metric_fruit_count']=0
            groups[ident] = group
        self.groups = groups
        self.group_history = dict(old_groups)
        self.group_history.update(groups)
        selected = None
        self.reason = 'observing'
        if self.locked is None:
            self.record_detection_window(groups, ambiguous, stamp)
        else:
            lock = self.locked
            visible_anchors = sorted(lock['anchors'] & set(visible))
            if self.locked_reacquire_sec:
                visible_anchors = [ident for ident in visible_anchors if ident not in ambiguous]
            if ambiguous & lock['anchors'] and (not self.locked_reacquire_sec or not visible_anchors):
                self.reason = 'fruit_identity_ambiguous'
            elif not visible_anchors:
                self.reason = 'locked_group_lost'
            else:
                # Build the tracked target from the original locked fruit IDs
                # only. Do not use the newly computed component center here:
                # an adjacent fruit group can merge with it as the viewpoint
                # changes, causing a sudden target shift or a false target-loss.
                raw = np.mean([visible[i]['det']['center'] for i in visible_anchors], axis=0)
                delta = raw-lock['center']
                if np.linalg.norm(delta) > self.cfg['max_center_step_px'] and not recovered:
                    self.reason = 'group_center_jump'
                else:
                    lock['center'] += self.cfg['center_filter_alpha']*delta
                    lock['last_seen'] = stamp
                    selected = self._locked_anchor_candidate(
                        lock, visible_anchors, visible, groups, stamp, use_depth)
                    selected['center'] = lock['center'].tolist()
                    excluded = sorted(set(visible)-lock['anchors'])
                    self.association_diagnostics.update(
                        locked_anchor_visible_ids=visible_anchors,
                        locked_neighbor_ids_excluded=excluded,
                        locked_anchor_only_selection=True,
                    )
                    self.reason = 'locked'
        return list(groups.values()), selected

    def _locked_anchor_candidate(self, lock, anchor_ids, visible, groups, stamp, use_depth):
        """Return a group-shaped observation containing only the locked fruits."""
        items = [visible[i]['det'] for i in anchor_ids]
        boxes = np.asarray([d['box'] for d in items], dtype=float)
        box = [float(boxes[:, 0].min()), float(boxes[:, 1].min()),
               float(boxes[:, 2].max()), float(boxes[:, 3].max())]
        depths = [float(d['depth_m']) for d in items
                  if use_depth and d.get('depth_m') is not None]
        prior = self.group_history.get(lock['id'], {})
        observations = [dict(
            id=i,
            center=list(map(float, visible[i]['det']['center'])),
            center_source=visible[i]['det'].get('center_source', 'bbox'),
            depth_m=visible[i]['det'].get('depth_m'),
            depth_diagnostics=visible[i]['det'].get('depth_diagnostics'),
            point_tracking_m=visible[i]['det'].get('point_tracking_m'),
            ripeness=visible[i]['det'].get('ripeness'),
        ) for i in anchor_ids]
        metric_points = [np.asarray(visible[i]['det']['point_tracking_m'], float)
                         for i in anchor_ids
                         if visible[i]['det'].get('point_tracking_m') is not None]
        center_tracking = (np.median(np.stack(metric_points), axis=0).tolist()
                           if metric_points else None)
        excluded = sorted(set(visible)-lock['anchors'])
        source_merged = any(
            group['merged'] and bool(set(group['members']) & lock['anchors'])
            for group in groups.values())
        return dict(
            id=lock['id'],
            members=anchor_ids,
            anchor_ids=sorted(lock['anchors']),
            center=np.mean([d['center'] for d in items], axis=0).tolist(),
            box=box,
            stamp=stamp,
            first=prior.get('first', stamp),
            frames=min((visible[i]['frames'] for i in anchor_ids), default=1),
            confidence=float(np.mean([d['confidence'] for d in items])),
            depth_m=None if not depths else min(depths),
            depth_source='nearest_valid_fruit_mask' if depths else 'unavailable',
            grouping='locked_anchor_subset',
            botanical_connection_verified=False,
            ripe_fraction=sum(d.get('ripeness', {}).get('status') == 'RIPE'
                              for d in items)/len(items),
            edge_clipped=self._edge_clipped(box),
            merged=False,
            source_group_merged=source_merged,
            excluded_neighbor_fruit_ids=excluded,
            signature=self._signature(items),
            fruit_observations=observations,
            center_tracking_m=center_tracking,
            metric_fruit_count=len(metric_points),
        )

    def record_detection_window(self, groups, ambiguous, stamp):
        frames = self.detection_frames
        window_start = stamp - self.detection_window_sec
        if self.detection_window_started is None or (frames and frames[-1][0] < window_start):
            frames.clear()
            self.detection_window_started = stamp
        while frames and frames[0][0] < window_start:
            frames.popleft()
        confirmed_ids = [ident for ident, group in groups.items()
                         if not group['merged'] and not ambiguous.intersection(group['members'])]
        # Count every fresh processed image, including images with no detections.
        frames.append((stamp, confirmed_ids))
        hits = Counter(ident for _, ids in frames for ident in ids)
        ready = self.detection_window_started <= window_start
        for ident, group in groups.items():
            group.update(detection_window_ready=ready, detection_window_frames=len(frames),
                         detection_hit_frames=hits[ident], detection_fraction=hits[ident] / len(frames))

    def proxy(self, group):
        return dict(center=tuple(group['center']), box=tuple(group['box']),
                    confidence=group['confidence'], mask=None, center_source='visual_group_centroid',
                    depth_m=group['depth_m'], cluster_id=group['id'])

    def _invalid_reason(self, d, *, use_depth=True):
        try:
            b = d['box']
            area=self._area(d)
            aspect=(b[2]-b[0])/max(1e-9,b[3]-b[1])
            if not np.isfinite([*b,*d['center'],d['confidence']]).all() or b[2]<=b[0] or b[3]<=b[1]:
                return 'invalid_geometry'
            threshold=(self.cfg.get('tracking_min_confidence',self.cfg['min_confidence'])
                       if self.locked is not None else self.cfg['min_confidence'])
            if d['confidence']<threshold:
                return 'low_confidence'
            if not self.cfg.get('min_fruit_area_px',80)<=area<=self.cfg.get('max_fruit_area_px',70000):
                return 'bbox_area'
            if not self.cfg.get('min_fruit_aspect',.5)<=aspect<=self.cfg.get('max_fruit_aspect',2.):
                return 'bbox_aspect'
            if use_depth and d.get('depth_m') is not None and not (math.isfinite(d['depth_m']) and d['depth_m']>0):
                return 'invalid_depth'
            return None
        except (KeyError, TypeError, ValueError):
            return 'malformed_detection'

    @staticmethod
    def _area(d):
        b=d['box']
        return (b[2]-b[0])*(b[3]-b[1])

    @staticmethod
    def _metric_point(d):
        point=d.get('point_tracking_m')
        if point is None:
            return None
        try:
            value=np.asarray(point,dtype=float)
            return value if value.shape==(3,) and np.isfinite(value).all() else None
        except (TypeError,ValueError):
            return None

    def _connected(self, a, b, whole_group=False, *, use_depth=True):
        diameter = (math.sqrt(self._area(a))+math.sqrt(self._area(b)))/2
        limit=(self.cfg.get('group_diameter_diameters',self.cfg['group_distance_diameters'])
               if whole_group else self.cfg['group_distance_diameters'])
        if np.linalg.norm(np.array(a['center'])-b['center']) > diameter*limit:
            return False
        da,db=a.get('depth_m'),b.get('depth_m')
        return not use_depth or da is None or db is None or abs(da-db)<=self.cfg['depth_coherence_m']

    @staticmethod
    def _signature(items):
        scores=[d.get('ripeness',{}).get('score') for d in items]
        valid=[s for s in scores if s is not None]
        return [len(items), None if not valid else float(np.mean(valid))]
