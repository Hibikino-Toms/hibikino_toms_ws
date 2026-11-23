"""Metric cutter geometry. Camera optical axes: right, down, forward.

The existing reference-yaw camera convention is retained. Calibration values
are never inferred from model class names, fruit size, or encoder counts.
"""
import math
import numpy as np


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def camera_transform(pose, target):
    t = np.eye(4)
    m = np.asarray(target['camera_to_end_effector'], float)
    r = rotation(pose[3]-math.radians(target['camera_reference_yaw_deg']))
    t[:3, :3] = r @ m[:3, :3]
    t[:3, 3] = np.asarray(pose[:3]) + r @ m[:3, 3]
    return t


def transform(t, points):
    return np.asarray(points) @ t[:3, :3].T + t[:3, 3]


def deproject(uv, depth, intrinsics):
    if hasattr(intrinsics, 'deproject'):
        return intrinsics.deproject(uv, depth)
    fx, fy, cx, cy = intrinsics
    uv = np.asarray(uv, float)
    d = np.asarray(depth, float)
    return np.stack(((uv[..., 0]-cx)*d/fx, (uv[..., 1]-cy)*d/fy, d), axis=-1)


def project(point, intrinsics):
    if hasattr(intrinsics, 'project'):
        return intrinsics.project(point)
    return np.asarray(point[:2])/point[2]*np.asarray(intrinsics[:2])+intrinsics[2:]


class Calibration:
    def __init__(self, cfg):
        self.cfg = cfg
        self.offset = np.asarray(cfg['camera_to_opening_optical_m'], float)
        self.axis = np.asarray(cfg['rail_axis_optical'], float)
        if self.offset.shape != (3,) or self.axis.shape != (3,) or not np.isfinite(np.r_[self.offset, self.axis]).all():
            raise ValueError('invalid camera/opening geometry')
        if abs(np.linalg.norm(self.axis)-1) > 1e-6:
            raise ValueError('rail_axis_optical must be a unit vector')
        self.counts_per_m = float(cfg['rail_counts_per_m'])
        if not math.isfinite(self.counts_per_m) or self.counts_per_m == 0:
            raise ValueError('rail_counts_per_m must be finite and nonzero')
        self.stroke = float(cfg['rail_stroke_m'])
        if not 0 < self.stroke <= .12:
            raise ValueError('rail_stroke_m must be in (0,.12]')

    def missing(self):
        keys = ('mount_verified', 'blade_is_hook', 'blade_geometry_verified', 'depth_error_verified')
        missing = [key for key in keys if self.cfg.get(key) is not True]
        for key in ('opening_half_size_m', 'body_spheres_m', 'closed_spheres_m',
                    'stem_axis_optical', 'retained_pedicel_m', 'position_uncertainty_m'):
            if self.cfg.get(key) is None:
                missing.append(key)
        return missing

    def require_motion(self):
        if self.missing():
            raise ValueError('CALIBRATION_REQUIRED: '+', '.join(self.missing()))
        half = np.asarray(self.cfg['opening_half_size_m'], float)
        stem = np.asarray(self.cfg['stem_axis_optical'], float)
        if half.shape != (3,) or not np.isfinite(half).all() or np.any(half <= 0):
            raise ValueError('opening_half_size_m must contain three positive lengths')
        if stem.shape != (3,) or not np.isfinite(stem).all() or abs(np.linalg.norm(stem)-1) > 1e-6:
            raise ValueError('stem_axis_optical must be unit length')
        for key in ('body_spheres_m', 'closed_spheres_m'):
            spheres = np.asarray(self.cfg[key], float)
            if spheres.ndim != 2 or spheres.shape[1] != 4 or len(spheres) == 0 or not np.isfinite(spheres).all() or np.any(spheres[:, 3] <= 0):
                raise ValueError(f'{key}: [x,y,z,radius] spheres required')
        for key in ('retained_pedicel_m', 'position_uncertainty_m'):
            if not math.isfinite(float(self.cfg[key])) or self.cfg[key] <= 0:
                raise ValueError(f'{key} must be positive')
        if np.min(half) <= self.cfg['position_uncertainty_m']:
            raise ValueError('opening smaller than calibrated uncertainty')

    def extension(self, encoder):
        return (float(encoder)-float(self.cfg['rail_home_count']))/self.counts_per_m

    def encoder(self, extension):
        if not 0 <= extension <= self.stroke:
            raise ValueError('entry outside calibrated rail stroke')
        return int(round(self.cfg['rail_home_count']+extension*self.counts_per_m))


def sphere_clear(depth_m, intr, center, radius, allowed=None, margin=0.):
    """Depth rays must prove the entire projected sphere unoccupied.

    Missing depth is unknown, never free. This cannot see occluded geometry.
    allowed marks only verified target-pedicel pixels in the cutting volume.
    """
    fx, fy, cx, cy = intr
    x, y, z = center
    r = radius+margin
    if r <= 0 or margin < 0 or z <= r or not np.isfinite([x, y, z, radius, margin]).all():
        return False, 'tool_outside_depth_frustum'
    # Tangent-ray bounds include perspective enlargement away from the optical
    # axis. Checking a rectangle is conservative; a centre-based disk is not.
    def bounds(a, f, principal):
        root = r*math.sqrt(a*a+z*z-r*r)
        return ((a*z-root)/(z*z-r*r)*f+principal,
                (a*z+root)/(z*z-r*r)*f+principal)
    left, right = bounds(x, fx, cx)
    top, bottom = bounds(y, fy, cy)
    extra = getattr(intr, 'projection_margin_px', 0.)
    x0, x1 = int(math.floor(left-extra)), int(math.ceil(right+extra))+1
    y0, y1 = int(math.floor(top-extra)), int(math.ceil(bottom+extra))+1
    if x0 < 0 or y0 < 0 or x1 > depth_m.shape[1] or y1 > depth_m.shape[0]:
        return False, 'tool_sweep_outside_image'
    samples = depth_m[y0:y1, x0:x1]
    permitted = np.zeros_like(samples, dtype=bool) if allowed is None else allowed[y0:y1, x0:x1]
    # Missing depth remains unknown even at a target-pedicel pixel.
    if np.any(~np.isfinite(samples) | (samples <= 0)):
        return False, 'unknown_depth_in_tool_sweep'
    if np.any(~permitted & (samples <= z+r)):
        return False, 'obstacle_or_occlusion_in_tool_sweep'
    return True, 'clear_visible_volume'
