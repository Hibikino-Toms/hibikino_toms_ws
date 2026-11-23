"""Target association and conservative, fruit-rooted pedicel hypotheses.

A peduncLe class prediction alone never grants permission to close a blade.
"""
from collections import deque
import uuid
import cv2
import numpy as np
from skimage.morphology import skeletonize
from .geometry import deproject, transform


class FruitLock:
    def __init__(self, cfg):
        self.cfg = cfg
        self.epoch = uuid.uuid4().hex
        self.ident = 0
        self.track = None
        self.click = None
        self.last_stamp = None
        self.reason = 'click_a_fruit'

    def select(self, detections, stamp):
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return None
        self.last_stamp = stamp
        fruit = [d for d in detections if d.get('class_name', '').lower() == 'tomato'
                 and d['mask'] is not None and d['confidence'] >= self.cfg['confidence']]
        if self.click is not None and self.track is None:
            x, y = map(int, self.click)
            self.click = None
            found = [d for d in fruit if 0 <= y < d['mask'].shape[0] and
                     0 <= x < d['mask'].shape[1] and d['mask'][y, x]]
            if len(found) != 1:
                self.reason = 'click_not_unique_fruit_mask'
                return None
            self.ident += 1
            self.track = found[0]
        elif self.track is None:
            return None
        else:
            old = self.track
            scored = []
            for d in fruit:
                shift = np.linalg.norm(np.asarray(d['center'])-old['center'])
                union = np.count_nonzero(d['mask'] | old['mask'])
                iou = np.count_nonzero(d['mask'] & old['mask'])/max(1, union)
                if shift <= self.cfg['association_gate_px'] and iou >= self.cfg['minimum_iou']:
                    scored.append((iou, d))
            scored.sort(key=lambda pair: pair[0], reverse=True)
            if not scored or (len(scored) > 1 and scored[0][0]-scored[1][0] < self.cfg['iou_margin']):
                self.reason = 'locked_fruit_lost_or_ambiguous'
                return None  # Retain ID/anchor; never switch to nearest fruit.
            self.track = scored[0][1]
        self.reason = 'locked'
        return self.track

    def reset(self):
        self.track = None
        self.click = None
        self.reason = 'click_a_fruit'


def branch_path(stem, fruits, selected, main, cfg):
    """Trace only the terminal branch from this fruit to the first junction.

    Return pixel path starting at visible fruit attachment, never continue
    through a junction onto a common truss axis. Attachment is a geometric
    hypothesis, not a trained calyx/keypoint detection.
    """
    skel = skeletonize(stem)
    coords = set(map(tuple, np.argwhere(skel)))
    if not coords:
        return None, 'no_pedicel_mask'
    dist = cv2.distanceTransform((~selected).astype('uint8'), cv2.DIST_L2, 5)
    gap = cfg['attachment_gap_px']
    fy, fx = np.nonzero(selected)
    if not len(fy):
        return None, 'empty_fruit_mask'
    top_limit = np.quantile(fy, cfg['attachment_top_fraction'])
    contact = np.zeros_like(stem, np.uint8)
    for y, x in coords:
        if y <= top_limit and dist[y, x] <= gap:
            contact[y, x] = 1
    n, labels = cv2.connectedComponents(contact, connectivity=8)
    if n != 2:
        return None, 'attachment_hidden_or_multiple'
    ys, xs = np.nonzero(contact)
    # Require attachment on the upper surface, not arbitrary side adjacency.
    fy, fx = np.nonzero(selected)
    if not len(fy) or float(np.mean(ys)) > np.quantile(fy, cfg['attachment_top_fraction']):
        return None, 'attachment_not_at_visible_calyx_region'
    root = min(zip(ys, xs), key=lambda p: (dist[p], p[0]))
    other = np.zeros_like(stem)
    for mask in fruits:
        if mask is not selected:
            other |= mask
    hazard = cv2.dilate((other | main).astype('uint8'), np.ones((3, 3), np.uint8)) > 0

    def neighbors(p):
        y, x = p
        out = []
        for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
            q = (y+dy, x+dx)
            if q in coords:
                if dy and dx and ((y+dy, x) in coords or (y, x+dx) in coords):
                    continue
                out.append(q)
        return out

    path, previous, current = [], None, root
    seen = set()
    while current not in seen:
        if hazard[current]:
            break
        seen.add(current)
        path.append(current)
        options = [p for p in neighbors(current) if p != previous]
        # At a root inside the contact area, prefer away from fruit only.
        if previous is None:
            options = [p for p in options if dist[p] >= dist[current]]
        if len(options) != 1:
            break
        previous, current = current, options[0]
    if len(path) < cfg['minimum_branch_pixels']:
        return None, 'branch_too_short_or_common_axis'
    return np.array(path)[:, ::-1], 'fruit_terminal_branch_hypothesis'


def metric_branch(path, depth, mask, intr, cfg, retained):
    """Multiple masked samples in each of three longitudinal regions.

    No fruit/background depth substitution and no single-pixel depth estimate.
    """
    samples = []
    radius = cfg['depth_radius_px']
    for u, v in path:
        y0, y1 = max(0, v-radius), min(depth.shape[0], v+radius+1)
        x0, x1 = max(0, u-radius), min(depth.shape[1], u+radius+1)
        patch = depth[y0:y1, x0:x1]
        valid = mask[y0:y1, x0:x1] & np.isfinite(patch) & (patch >= cfg['min_depth_m']) & (patch <= cfg['max_depth_m'])
        yy, xx = np.nonzero(valid)
        vals = patch[valid]
        if len(vals) < cfg['min_depth_samples'] or np.ptp(vals) > cfg['depth_spread_m']:
            samples.append(None)
        else:
            samples.append((deproject([u, v], float(np.median(vals)), intr), len(vals)))
    if any(not any(samples[i] is not None for i in group) for group in np.array_split(np.arange(len(path)), 3)):
        return None, 'pedicel_depth_not_supported_in_three_regions'
    good = [i for i, value in enumerate(samples) if value is not None]
    if good[0] > cfg['max_depth_gap_pixels'] or len(samples)-1-good[-1] > cfg['max_depth_gap_pixels']:
        return None, 'attachment_or_branch_end_depth_missing'
    if max(np.diff(good), default=0) > cfg['max_depth_gap_pixels']:
        return None, 'pedicel_depth_gap'
    points = np.array([samples[i][0] for i in good])
    if np.max(np.linalg.norm(np.diff(points, axis=0), axis=1), initial=0) > cfg['max_segment_jump_m']:
        return None, 'pedicel_depth_discontinuity'
    lengths = np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    if lengths[-1] < retained + cfg['junction_margin_m']:
        return None, 'insufficient_stem_before_junction'
    j = max(1, int(np.searchsorted(lengths, retained)))
    ratio = (retained-lengths[j-1])/max(1e-9, lengths[j]-lengths[j-1])
    cut = points[j-1] + ratio*(points[j]-points[j-1])
    left = max(0, int(np.searchsorted(lengths, max(0., retained-.004)))-1)
    right = min(len(points)-1, int(np.searchsorted(lengths, retained+.004)))
    tangent = points[right]-points[left]
    norm = np.linalg.norm(tangent)
    if norm < .001:
        return None, 'stem_direction_unresolved'
    return dict(point_camera=cut.tolist(), tangent_camera=(tangent/norm).tolist(),
                attachment_camera=points[0].tolist(), path_pixels=path.tolist(),
                retained_m=retained, branch_length_m=float(lengths[-1]),
                depth_samples=sum(samples[i][1] for i in good)), 'candidate'


class TemporalCandidate:
    def __init__(self, count, tolerance):
        self.items = deque(maxlen=count)
        self.tolerance = tolerance
        self.last_stamp = -1.

    def update(self, candidate, stamp, token):
        if stamp <= self.last_stamp:
            return False
        self.last_stamp = stamp
        if candidate is None:
            self.items.clear()
            return False
        p = np.asarray(candidate['point_base'])
        if self.items and (self.items[-1][0] != token or np.linalg.norm(self.items[-1][1]-p) > self.tolerance):
            self.items.clear()
        self.items.append((token, p))
        return bool(len(self.items) == self.items.maxlen and np.max(np.ptp([p for _, p in self.items], axis=0)) <= self.tolerance)
