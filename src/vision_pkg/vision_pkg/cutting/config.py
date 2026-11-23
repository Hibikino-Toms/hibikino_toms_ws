"""Fail before starting nodes when cutting limits/calibration are inconsistent."""
import math
import numpy as np
import yaml
from .geometry import Calibration


class UniqueLoader(yaml.SafeLoader):
    pass


def _mapping(loader, node, deep=False):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if key in result:
            raise ValueError(f'duplicate YAML key: {key}')
        result[key] = loader.construct_object(value_node, deep=deep)
    return result


UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _mapping)


def validate(root):
    c = root['cutting']
    for key in ('hardware_motion_enabled', 'observation_only'):
        if type(c[key]) is not bool:
            raise ValueError(f'cutting.{key} must be a boolean')
    cal = Calibration(c['calibration'])
    for section in ('motion', 'perception'):
        for key, value in c[section].items():
            if isinstance(value, list):
                continue
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f'cutting.{section}.{key} must be finite numeric')
            zero_allowed = key in ('rail_tolerance_counts', 'max_reobservations')
            if value < 0 or (value == 0 and not zero_allowed):
                raise ValueError(f'cutting.{section}.{key} must be positive')
    p, m = c['perception'], c['motion']
    for key in ('confidence', 'minimum_iou', 'iou_margin', 'attachment_top_fraction'):
        if not 0 < p[key] <= 1:
            raise ValueError(f'perception.{key} must be in (0,1]')
    if p['min_depth_m'] >= p['max_depth_m']:
        raise ValueError('invalid depth interval')
    for key in ('depth_radius_px', 'min_depth_samples', 'stable_frames', 'verification_frames', 'severed_gap_px'):
        if int(p[key]) != p[key]:
            raise ValueError(f'{key} must be integer')
    if int(p['severed_gap_px']) % 2 == 0:
        raise ValueError('severed_gap_px must be odd')
    for key in ('max_alignment_steps', 'max_reobservations', 'rail_pwm', 'rail_tolerance_counts'):
        if int(m[key]) != m[key]:
            raise ValueError(f'{key} must be integer')
    if not m['insertion_step_m'] <= m['max_insertion_m'] <= cal.stroke:
        raise ValueError('entry step/cap exceed calibrated stroke')
    if not 0 < m['entry_standoff_m'] <= m['max_insertion_m'] or not 0 < m['rail_pwm'] <= 255:
        raise ValueError('invalid entry standoff or rail PWM')
    if m['rail_tolerance_counts']/abs(cal.counts_per_m) > m['align_tolerance_m']:
        raise ValueError('rail tolerance exceeds cutting alignment tolerance')
    if m['max_stem_angle_deg'] >= 90 or m['align_step_m'] > m['max_alignment_travel_m']:
        raise ValueError('invalid stem angle or alignment travel cap')
    matrix = np.asarray(root['target']['camera_to_end_effector'], float)
    if (matrix.shape != (4,4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3], [0,0,0,1], atol=1e-6)
            or not np.allclose(matrix[:3,:3].T @ matrix[:3,:3], np.eye(3), atol=1e-6)
            or not math.isclose(float(np.linalg.det(matrix[:3,:3])), 1., abs_tol=1e-6)):
        raise ValueError('camera_to_end_effector must be a rigid right-handed transform')
    views = np.asarray(m['reobserve_offsets_camera_m'], float)
    if views.ndim != 2 or views.shape[1] != 3 or not np.isfinite(views).all():
        raise ValueError('reobserve offsets must be finite N x 3')
    if not cal.missing():
        cal.require_motion()
    return cal
