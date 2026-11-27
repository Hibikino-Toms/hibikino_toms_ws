"""Timestamped RGB-D records. All metric data is metres, transforms map optical to map."""
from dataclasses import dataclass, field
from pathlib import Path
import json
import math
import cv2
import numpy as np
import yaml
from vision_pkg.cutting.geometry import deproject, project, transform


def settings(path):
    with open(path, encoding='utf-8') as stream:
        cfg = yaml.safe_load(stream)
    for key in ('confidence','peduncle_confidence'):
        value=cfg['detector'].get(key)
        if key=='peduncle_confidence' and value is None:continue
        if value is None or not math.isfinite(float(value)) or not 0<=float(value)<=1:
            raise ValueError('detector.'+key+' must be between 0 and 1')
    # Fail closed on malformed dimensions, NaNs, or a non-unit rail axis.
    h = cfg['hook']
    for key in ('outer_width_m', 'opening_width_m', 'insertion_m', 'claw_thickness_m',
                'barb_tip_radius_m', 'position_uncertainty_m', 'depth_uncertainty_m',
                'clearance_margin_m', 'sweep_sample_m'):
        if not math.isfinite(float(h[key])) or h[key] <= 0:
            raise ValueError('hook.'+key+' must be finite and positive')
    if not h['opening_width_m'] < h['outer_width_m']:
        raise ValueError('opening_width_m must be smaller than outer_width_m')
    lo, hi = h['insertion_acceptance_m']
    if not 0 < lo <= h['insertion_m'] <= hi <= cfg['calibration']['rail_stroke_m']:
        raise ValueError('invalid insertion acceptance interval')
    lo, hi = cfg['views']['distance_range_m']
    if not lo <= cfg['views']['distance_m'] <= hi:
        raise ValueError('view distance outside configured range')
    axis = np.asarray(cfg['calibration']['rail_axis_optical'], float)
    if axis.shape != (3,) or not np.isfinite(axis).all() or abs(np.linalg.norm(axis)-1) > 1e-6:
        raise ValueError('rail_axis_optical must be a unit vector')
    c=cfg['calibration']
    if c.get('j3_to_camera_translation_m') is not None:
        translation=np.asarray(c['j3_to_camera_translation_m'],float)
        if translation.shape!=(3,) or not np.isfinite(translation).all():
            raise ValueError('j3_to_camera_translation_m must be finite XYZ metres')
    if c.get('roll_radians_per_count') is not None:
        if not math.isfinite(c['roll_radians_per_count']) or c['roll_radians_per_count']==0:
            raise ValueError('roll_radians_per_count must be finite and nonzero')
        axis=np.asarray(c.get('roll_axis_optical',[0.,0.,1.]),float)
        if axis.shape!=(3,) or not np.isfinite(axis).all() or not np.isclose(np.linalg.norm(axis),1.):
            raise ValueError('roll_axis_optical must be unit XYZ')
    p=cfg['perception']
    lo,hi=p['retained_range_m']
    if not 0<lo<=p['retained_distance_m']<=hi:
        raise ValueError('perception.retained_distance_m must be inside retained_range_m')
    if p.get('fruit_body_enabled',False):
        ratio=p.get('fruit_body_opening_ratio',.22)
        if not math.isfinite(ratio) or not 0<ratio<1:
            raise ValueError('fruit_body_opening_ratio must be between 0 and 1')
        for key in ('branch_depth_margin_m','attachment_outside_px','attachment_trace_m',
                    'attachment_max_paths','attachment_score_margin','axis_max_deviation_deg',
                    'attachment_jump_m','attachment_reacquire_frames','calyx_endpoint_advantage_ratio'):
            if not math.isfinite(float(p[key])) or p[key]<=0:
                raise ValueError('perception.'+key+' must be finite and positive')
        if p['axis_max_deviation_deg']>=90:
            raise ValueError('axis_max_deviation_deg must be less than 90 degrees')
        for key in ('attachment_max_paths','attachment_reacquire_frames'):
            if int(p[key])!=p[key]:raise ValueError('perception.'+key+' must be an integer')
        for key in ('attachment_hint_max_age_sec','attachment_hint_gate_m'):
            value=p.get(key,1. if key.endswith('sec') else .004)
            if not math.isfinite(float(value)) or value<=0:raise ValueError('perception.'+key+' must be positive')
        alpha=p.get('attachment_reference_alpha',.35)
        if not math.isfinite(float(alpha)) or not 0<alpha<=1:
            raise ValueError('attachment_reference_alpha must be in (0,1]')
    if p.get('fragment_fusion_enabled'):
        for key in ('fragment_merge_m','fragment_edge_max_m','fragment_tangent_gate_deg',
                    'fragment_min_pixels','fragment_max_nodes','fragment_max_paths'):
            if not math.isfinite(float(p[key])) or p[key]<=0:raise ValueError('perception.'+key+' must be positive')
        if p['fragment_min_pixels']<3:raise ValueError('fragments need at least three observed pixels')
    if p.get('curve_enabled'):
        for key in ('local_axis_window_m','curve_max_turn_deg','curve_min_radius_m'):
            if not math.isfinite(float(p[key])) or p[key]<=0:raise ValueError('perception.'+key+' must be positive')
    return cfg


def plain(obj):
    if isinstance(obj, np.ndarray):
        return plain(obj.tolist())
    if isinstance(obj, (np.integer, np.floating, np.bool_)):
        return plain(obj.item())
    if isinstance(obj, float) and not math.isfinite(obj):
        return None
    if isinstance(obj, dict):
        return {str(k): plain(v) for k, v in obj.items() if not str(k).startswith('_')}
    if isinstance(obj, (list, tuple)):
        return [plain(v) for v in obj]
    return obj


@dataclass
class Frame:
    rgb: np.ndarray
    depth: np.ndarray
    intr: object
    t_map_camera: np.ndarray
    stamp: float
    detections: list
    frame_id: str = 'hook_map'
    pose_gap_sec: float = 0.
    simulated: bool = False
    metadata: dict = field(default_factory=dict)

    def validate(self):
        if (self.rgb.ndim != 3 or self.rgb.shape[2] != 3 or self.depth.shape != self.rgb.shape[:2]
                or not math.isfinite(self.stamp) or not math.isfinite(self.pose_gap_sec)):
            raise ValueError('invalid RGB-D shape/timestamp')
        t = np.asarray(self.t_map_camera, float)
        if (t.shape != (4,4) or not np.isfinite(t).all()
                or not np.allclose(t[3], [0,0,0,1])
                or not np.allclose(t[:3,:3].T@t[:3,:3], np.eye(3), atol=1e-5)
                or np.linalg.det(t[:3,:3]) < .999):
            raise ValueError('T_map_camera must be rigid, right handed, captured at image time')
        if len(self.intr) != 4 or not np.isfinite(self.intr).all() or min(self.intr[:2]) <= 0:
            raise ValueError('invalid intrinsics')
        for d in self.detections:
            if d.get('mask') is not None and np.shape(d['mask']) != self.depth.shape:
                raise ValueError('mask not aligned with RGB-D')

    def ray_grid(self):
        grid = getattr(self.intr, '_hook_ray_grid', None)
        if grid is None or grid.shape[:2] != self.depth.shape:
            h, w = self.depth.shape
            if hasattr(self.intr, 'deproject') and not self.intr.pinhole:
                # Keep SDK distortion correction and reuse its rays across views.
                grid = np.array([
                    [self.intr.deproject([u, v], 1.) for u in range(w)]
                    for v in range(h)
                ], dtype=np.float32)
            else:
                y, x = np.indices((h, w), dtype=np.float32)
                fx, fy, cx, cy = self.intr
                grid = np.stack(((x-cx)/fx, (y-cy)/fy, np.ones_like(x)), axis=-1)
            if hasattr(self.intr, 'deproject'):
                self.intr._hook_ray_grid = grid
        return grid

    def points(self, mask=None, stride=1):
        valid = np.isfinite(self.depth) & (self.depth > .03) & (self.depth < 2.)
        if mask is not None:
            valid &= mask.astype(bool)
        y, x = np.nonzero(valid)
        x, y = x[::stride], y[::stride]
        points = self.ray_grid()[y, x] * self.depth[y, x, None]
        return transform(self.t_map_camera, points)


def save_frame(folder, index, frame):
    frame.validate()
    root = Path(folder); root.mkdir(parents=True, exist_ok=True)
    name = f'{index:05d}'
    cv2.imwrite(str(root/(name+'.png')), frame.rgb)
    arrays = {'depth_m': frame.depth}
    detections = []
    for i, d in enumerate(frame.detections):
        info = {k:v for k,v in d.items() if k != 'mask'}
        if d.get('mask') is not None:
            arrays['mask_'+str(i)] = d['mask'].astype(np.uint8)
            info['mask_key'] = 'mask_'+str(i)
        detections.append(plain(info))
    np.savez_compressed(root/(name+'.npz'), **arrays)
    record = dict(rgb=name+'.png', data=name+'.npz', intrinsics=list(frame.intr),
        t_map_camera=frame.t_map_camera.tolist(), stamp=frame.stamp,
        frame_id=frame.frame_id, pose_gap_sec=frame.pose_gap_sec,
        simulated=frame.simulated, metadata=plain(frame.metadata), detections=detections)
    distortion = getattr(frame.intr, 'intrinsics', None)
    if distortion is not None:
        record['distortion'] = dict(model=str(distortion.model), coeffs=list(distortion.coeffs),
                                    width=distortion.width, height=distortion.height)
    (root/(name+'.json')).write_text(json.dumps(record, indent=2), encoding='utf-8')
    return str(root/(name+'.json'))


def load_frame(path):
    path = Path(path)
    record = json.loads(path.read_text(encoding='utf-8'))
    rgb = cv2.imread(str(path.parent/record['rgb']))
    intr = record['intrinsics']
    if 'distortion' in record:
        from .cut_intrinsics import camera_model
        info = record['distortion']
        intr = camera_model(info['width'],info['height'],tuple(intr),info['model'],tuple(info['coeffs']))
    with np.load(path.parent/record['data'], allow_pickle=False) as data:
        dets = [dict(d, mask=(data[d['mask_key']].astype(bool) if d.get('mask_key') else None))
                for d in record['detections']]
        frame = Frame(rgb, data['depth_m'].copy(), intr, np.array(record['t_map_camera']),
                      float(record['stamp']), dets, record['frame_id'], record['pose_gap_sec'],
                      record['simulated'], record.get('metadata', {}))
    frame.validate()
    return frame
