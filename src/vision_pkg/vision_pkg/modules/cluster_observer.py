"""Conservative visual fruit groups. A visual group is not botanical proof.

Fruit tracks are matched one-to-one. Groups use scale-normalised proximity,
with optional depth coherence for an already selected target.
Locked groups never silently substitute a new component after split/merge.
"""
import math
import uuid
from collections import Counter, deque
import numpy as np


class ClusterObserver:
    def __init__(self, cfg, width, height, *, detection_window_sec=2.0):
        self.cfg, self.width, self.height = cfg, width, height
        self.epoch = uuid.uuid4().hex
        self.fruits, self.groups = {}, {}
        self.group_history = {}
        self.next_fruit = self.next_group = 0
        self.locked = None
        self.last_stamp = 0.
        self.detection_window_sec = float(detection_window_sec)
        self.detection_frames = deque()
        self.detection_window_started = None
        self.reason = 'observing'
        self.association_diagnostics = {}
        for key in ('fruit_gate_px', 'fruit_lost_sec', 'group_distance_diameters',
                    'depth_coherence_m', 'center_filter_alpha', 'max_center_step_px'):
            if not math.isfinite(float(cfg[key])) or cfg[key] <= 0:
                raise ValueError('invalid clusters.'+key)
        if not 0 < cfg['center_filter_alpha'] <= 1:
            raise ValueError('center_filter_alpha must be within (0,1]')

    def lock(self, group_id):
        g = self.groups.get(group_id, self.group_history.get(group_id))
        if g is None or self.last_stamp-g['stamp']>self.cfg['fruit_lost_sec']:
            return False
        self.detection_frames.clear()
        self.detection_window_started = None
        self.locked = dict(id=group_id, anchors=set(g['members']), center=np.array(g['center']),
                           last_seen=g['stamp'], merged_with=set())
        return True

    def unlock(self):
        self.locked = None

    def update(self, detections, stamp, *, use_depth=True):
        if not math.isfinite(stamp) or stamp <= self.last_stamp:
            self.reason = 'stale_cluster_frame'
            return [], None
        self.last_stamp = stamp
        raw_count = len(detections)
        accepted, rejected = [], []
        for index, detection in enumerate(detections):
            reason = self._invalid_reason(detection, use_depth=use_depth)
            if reason is None:
                accepted.append(detection)
            else:
                rejected.append(dict(index=index, reason=reason))
        detections = accepted
        previous = {i: f for i, f in self.fruits.items()
                    if stamp-f['stamp'] <= self.cfg['fruit_lost_sec']}
        pairs = []
        for index, det in enumerate(detections):
            area = self._area(det)
            for ident, old in previous.items():
                ratio = area/self._area(old['det'])
                distance = np.linalg.norm(np.array(det['center'])-old['det']['center'])
                if .4 <= ratio <= 2.5 and distance <= self.cfg['fruit_gate_px']:
                    pairs.append((float(distance), index, ident))
        used, assigned, ambiguous = set(), {}, set()
        # Close alternatives to either endpoint are ambiguous, not identity swaps.
        for distance, index, ident in sorted(pairs):
            if index in assigned or ident in used:
                continue
            rivals = [p[0] for p in pairs if p[1] == index and p[2] != ident and p[2] not in used]
            reverse = [p[0] for p in pairs if p[2] == ident and p[1] != index and p[1] not in assigned]
            if any(abs(value-distance) < self.cfg['association_ambiguity_px'] for value in rivals+reverse):
                ambiguous.add(ident)
                continue
            assigned[index]=ident
            used.add(ident)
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
        self.fruits = dict(previous)
        self.fruits.update(visible)
        self.association_diagnostics = dict(raw_count=raw_count,accepted_count=len(detections),
            rejected=rejected,ambiguous_fruit_ids=sorted(ambiguous),visible_fruit_ids=sorted(visible),
            locked_anchor_ids=[] if self.locked is None else sorted(self.locked['anchors']))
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
                edge_clipped=(box[0] < self.cfg['edge_margin_px'] or box[1] < self.cfg['edge_margin_px']
                    or box[2] > self.width-self.cfg['edge_margin_px'] or box[3] > self.height-self.cfg['edge_margin_px']),
                merged=len(overlaps)>1, signature=self._signature(items))
            group['fruit_observations']=[dict(id=i,center=list(map(float,visible[i]['det']['center'])),
                center_source=visible[i]['det'].get('center_source','bbox'),
                depth_m=visible[i]['det'].get('depth_m'),
                depth_diagnostics=visible[i]['det'].get('depth_diagnostics'),
                ripeness=visible[i]['det'].get('ripeness')) for i in sorted(members)]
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
            hits = [g for g in groups.values() if set(g['members']) & lock['anchors']]
            if ambiguous & lock['anchors']:
                self.reason = 'fruit_identity_ambiguous'
            elif len(hits) > 1:
                self.reason = 'locked_group_split'
            elif not hits:
                self.reason = 'locked_group_lost'
            elif hits[0]['merged'] or (set(hits[0]['members']) & lock['merged_with']):
                lock['merged_with'].update(set(hits[0]['members'])-lock['anchors'])
                self.reason = 'locked_group_merged'
            else:
                group = hits[0]
                raw = np.array(group['center'])
                delta = raw-lock['center']
                if np.linalg.norm(delta) > self.cfg['max_center_step_px']:
                    self.reason = 'group_center_jump'
                else:
                    lock['center'] += self.cfg['center_filter_alpha']*delta
                    lock['last_seen'] = stamp
                    group['center'] = lock['center'].tolist()
                    group['id'] = lock['id']
                    selected = group
                    self.reason = 'locked'
        return list(groups.values()), selected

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
