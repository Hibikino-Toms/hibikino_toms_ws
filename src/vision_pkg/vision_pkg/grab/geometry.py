"""Metric tomato-surface fitting and calibrated two-finger geometry."""

import math
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from vision_pkg.cutting.geometry import deproject, project


def rotation_y(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


class FingerGeometry:
    """Parametric two-finger geometry from measured lengths and servo angles.

    Only fingertip boxes participate in obstacle checks. The measured CAD/STL
    from the former hook end effector is intentionally not used.
    """

    def __init__(self, cfg, mesh=None):
        self.cfg = cfg
        self.length = float(cfg["finger_length_m"])
        self.half_spacing = float(cfg["horn_half_spacing_m"])
        self.straight_gap = float(cfg.get("finger_tip_gap_straight_m", 0.028))
        self.tip_size = np.asarray(cfg.get("finger_tip_box_m", [0.001, 0.003, 0.001]), float)
        self.vertices = self._box_points(self.tip_size)
        self.depth = float(cfg["grasp_depth_m"])

    @staticmethod
    def _box_points(size):
        half = np.asarray(size, dtype=float) / 2.0
        # Sample the tiny calibrated fingertip volume at 0.5mm spacing. Eight
        # corners alone can miss a point-cloud obstacle near the middle of a
        # face and overestimate clearance by several millimetres.
        axes = [
            np.linspace(-half[i], half[i], max(2, int(math.ceil(size[i] / 0.0005)) + 1))
            for i in range(3)
        ]
        return np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)

    def _angles(self, right_deg, left_deg):
        return math.radians(180.0 - float(right_deg)), math.radians(float(left_deg) - 180.0)

    def _inner_gap(self, right_deg, left_deg):
        right, left = self._angles(right_deg, left_deg)
        # 28mm is the measured inner gap at the straight pose. Each direct
        # drive finger moves its tip outwards by L*sin(open_angle).
        return self.straight_gap + self.length * (math.sin(right) + math.sin(left))

    def gap(self, right_deg, left_deg, depth):
        # Current model has no depth-varying finger curvature: at any point
        # along the straight finger span, servo angle determines the gap.
        return self._inner_gap(right_deg, left_deg)

    def opening(self, diameter, depth=None, margin=None):
        grip_depth = self.cfg["grasp_depth_m"] if depth is None else float(depth)
        if grip_depth <= 0 or grip_depth > self.length:
            raise ValueError("grasp depth outside measured finger length")
        close_right, close_left = self.cfg["grasp_close_degrees"]
        if self.gap(close_right, close_left, grip_depth) >= diameter - 0.002:
            raise ValueError("fruit too small for closed finger envelope")
        self.depth = grip_depth
        wanted = diameter + (self.cfg["opening_margin_m"] if margin is None else margin)
        samples = [
            (a, self.gap(180 - a, 180 + a, self.depth))
            for a in np.linspace(-12, 90, 409)
        ]
        feasible = [(a, g) for a, g in samples if g >= wanted]
        if not feasible:
            raise ValueError("fruit exceeds available gripper gap")
        a, g = min(feasible, key=lambda item: item[1] - wanted)
        return [180.0, 180 - a, 180 + a], g

    def measured_gap(self, degrees, depth=None):
        """Estimate the inner jaw gap from CAD and measured servo angles (m)."""
        grip_depth = self.cfg["grasp_depth_m"] if depth is None else float(depth)
        return self.gap(float(degrees[1]), float(degrees[2]), grip_depth)

    def points(self, degrees):
        roll = rotation_y(math.radians(float(degrees[0]) - 180.0))
        tips = []
        for servo, side in ((degrees[1], 1.0), (degrees[2], -1.0)):
            a = math.radians(180.0 - float(servo)) if side > 0 else math.radians(float(servo) - 180.0)
            # The tip centre orbits its own servo horn axis. The horn axes are
            # +/-half_spacing from the tool centre; at a straight pose this
            # also gives the configured inner gap after subtracting tip width.
            x = side * (self.half_spacing + self.length * math.sin(a))
            y = float(self.cfg.get("horn_forward_m", 0.0)) + self.length * math.cos(a)
            centre = np.array([x, y, 0.0])
            in_plane = -a if side > 0 else a
            c, s = math.cos(in_plane), math.sin(in_plane)
            finger_rotation = np.array(
                [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
            )
            tips.append(((self.vertices @ finger_rotation.T) + centre) @ roll.T)
        return np.vstack(tips)


class FruitShapeError(ValueError):
    """The depth points do not support a usable 3D fruit centre."""


def fit_fruit(frame, detection, cfg, gap_axis_camera=None, *, include_surface=False):
    mask = detection.get("mask")
    if mask is None:
        raise ValueError("fruit segmentation mask required")
    # Keep the full segmentation silhouette for the current roll/finger-gap
    # diameter estimate; erosion biases the fruit opening too small.
    mask = mask.astype(bool)
    v, u = np.nonzero(mask)
    mask_pixel_count = len(u)
    depth = frame.depth[v, u]
    valid = np.isfinite(depth) & (depth > 0.06) & (depth < 0.6)
    if (
        valid.sum() < cfg["minimum_surface_points"]
        or valid.mean() < cfg["minimum_valid_depth_fraction"]
    ):
        raise ValueError("insufficient fruit depth support")
    u, v, depth = u[valid], v[valid], depth[valid]
    # Reject disconnected far depth before fitting. Do not substitute background.
    near = np.percentile(depth, 20)
    keep = abs(depth - near) < cfg["maximum_depth_spread_m"]
    u, v, depth = u[keep], v[keep], depth[keep]
    if len(depth) < cfg["minimum_surface_points"]:
        raise ValueError("depth cluster too small")
    if hasattr(frame, "ray_grid"):
        full_points = frame.ray_grid()[v, u] * depth[:, None]
    else:
        full_points = np.array([
            frame.intr.deproject([a, b], d)
            for a, b, d in zip(u, v, depth)
        ])
    # Reject isolated 3-D points by local surface support. A radial cutoff
    # around the cloud median incorrectly discards genuine silhouette points
    # and biases the maximum mask diameter low.
    support = cKDTree(full_points).query_ball_point(
        full_points, r=0.006, return_length=True
    )
    inlier = support >= 4
    if int(inlier.sum()) < cfg["minimum_surface_points"]:
        raise ValueError("robust fruit surface has too few depth inliers")
    full_points, depth, u, v = (
        full_points[inlier], depth[inlier], u[inlier], v[inlier]
    )
    diameter, axis = fruit_diameter(full_points, cfg, gap_axis_camera)
    pixels = np.column_stack((u, v))
    median_uv = np.median(pixels, axis=0)
    seed_uv = pixels[np.argmin(np.sum((pixels - median_uv)**2, axis=1))]
    ray = deproject(seed_uv, 1.0, frame.intr)
    points = full_points[::max(1, math.ceil(len(full_points) / 1200))]
    surface_z = float(np.median(depth))
    front_z = float(np.percentile(depth, 10))
    lo = 0.005
    hi = cfg["maximum_diameter_m"] / 2 + cfg["position_uncertainty_m"]
    lateral = np.percentile(full_points[:, :2], [2, 98], axis=0)
    radius0 = float(np.clip(max(lateral[1] - lateral[0]) / 2, lo, hi))
    centre0 = ray * max(surface_z, front_z + radius0 / np.linalg.norm(ray))
    fit = least_squares(
        lambda x: np.linalg.norm(points - x[:3], axis=1) - x[3],
        np.r_[centre0, radius0],
        bounds=(np.r_[centre0 - 0.08, lo], np.r_[centre0 + 0.08, hi]),
        loss="soft_l1",
        f_scale=0.002,
    )
    residual = float(np.median(abs(fit.fun)))
    centre, radius = fit.x[:3], float(fit.x[3])
    uv = project(centre, frame.intr) if centre[2] > 0 else np.full(2, np.nan)
    # A shallow patch can fit the side of a sphere centred outside the fruit.
    # Check the reprojection against the measured silhouette before using it as an aim.
    spans = np.ptp(np.percentile(pixels, [5, 95], axis=0), axis=0)
    central = np.all(abs(uv - seed_uv) <= np.maximum(8.0, 0.35 * spans))
    supported = False
    if central:
        x, y = np.rint(uv).astype(int)
        supported = (
            0 <= y < mask.shape[0] and 0 <= x < mask.shape[1] and mask[y, x]
            and np.any(np.sum((pixels - uv)**2, axis=1) <= 8.0**2)
        )
    method = "free_sphere"
    if not supported:
        # Refit depth and radius on the calibrated ray through a supported
        # central pixel. Keep the same residual test and metric surface points.
        anchored = least_squares(
            lambda x: np.linalg.norm(points - ray * x[0], axis=1) - x[1],
            [centre0[2], radius0],
            bounds=([surface_z, max(lo, 0.8 * radius0)],
                    [surface_z + hi, min(hi, 1.5 * radius0)]),
            loss="soft_l1", f_scale=0.002,
        )
        centre, radius = ray * anchored.x[0], float(anchored.x[1])
        residual = float(np.median(abs(anchored.fun)))
        method = "mask_anchored_sphere"
        uv = project(centre, frame.intr)
    if residual > cfg["maximum_sphere_fit_error_m"]:
        raise FruitShapeError(f"fruit {method} residual {residual * 1000:.1f} mm exceeds limit")
    if centre[2] < surface_z:
        raise FruitShapeError(
            f"fruit sphere centre {(surface_z - centre[2]) * 1000:.1f} mm in front of median surface"
        )
    fruit = dict(
        centre=centre,
        sphere_radius_m=radius,
        centre_method=method,
        centre_pixel=uv.tolist(),
        diameter=diameter,
        diameter_axis_camera=axis.tolist(),
        front=front_z,
        depth_support_fraction=len(full_points) / mask_pixel_count,
        uncertainty=max(float(residual), cfg["position_uncertainty_m"]),
        pixels=[float(np.median(u)), float(np.median(v))],
    )
    if include_surface:
        fruit["surface_points"] = full_points
    return fruit


def fruit_diameter(surface_points, cfg, gap_axis_camera):
    """Measure the supported optical-frame surface along the finger-gap axis."""
    if gap_axis_camera is None:
        gap_axis_camera = np.array([1.0, 0.0, 0.0])
    gap_axis_camera = np.asarray(gap_axis_camera, dtype=float)
    if gap_axis_camera.shape != (3,) or not np.isfinite(gap_axis_camera).all():
        raise ValueError("gap axis must be a finite 3-D camera-frame vector")
    axis_norm = float(np.linalg.norm(gap_axis_camera))
    if axis_norm < 1e-6:
        raise ValueError("gap axis is degenerate")
    gap_axis_camera = gap_axis_camera / axis_norm
    projected = np.einsum("ij,j->i", surface_points, gap_axis_camera)
    lower, upper = np.percentile(projected, [2.0, 98.0])
    estimated_diameter = float(upper - lower)
    if not cfg["minimum_diameter_m"] <= estimated_diameter <= cfg["maximum_diameter_m"]:
        raise ValueError(
            "robust 3-D mask diameter %.1fmm outside configured %.1f-%.1fmm range; "
            "partial mask or weak surface curvature may have biased the fit"
            % (
                1000.0 * estimated_diameter,
                1000.0 * cfg["minimum_diameter_m"],
                1000.0 * cfg["maximum_diameter_m"],
            )
        )
    return estimated_diameter, gap_axis_camera


class TomatoObstacles:
    """Keep each registered tomato surface separate until the target is known."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.views = []

    def clear(self):
        self.views.clear()

    def add(self, frame):
        if self.views and frame.stamp <= self.views[-1][0]:
            return
        self.views = [
            view for view in self.views if frame.stamp - view[0] <= self.cfg["fusion_window_sec"]
        ]
        pose = frame.t_map_camera
        if self.views:
            previous = self.views[-1][1]
            translation = np.linalg.norm(pose[:3, 3] - previous[:3, 3])
            relative = previous[:3, :3].T @ pose[:3, :3]
            angle = math.acos(np.clip((np.trace(relative) - 1) / 2, -1, 1))
            if translation < 0.003 and angle < math.radians(2):
                self.views.pop()

        fruits = []
        for index, detection in enumerate(frame.detections):
            mask = detection.get("mask")
            class_name = str(detection.get("class_name", "")).casefold()
            if class_name not in ("tomato", "peduncle", "main-stem") or mask is None:
                continue
            points = frame.points(mask=mask, stride=8)
            if len(points):
                # Keep voxel samples per fruit so an overlap between masks
                # cannot remove the neighbour's points along with the target.
                _, indices = np.unique(
                    np.floor(points / 0.001).astype(np.int32), axis=0, return_index=True
                )
                fruits.append((index, class_name, points[indices]))
        self.views.append((frame.stamp, pose, fruits))
        self.views = self.views[-self.cfg["max_views"]:]

    def for_target(self, target=None, *, moved_centre=None, current_stamp=None):
        clouds = []
        sources = []
        excluded = []
        known = {} if target is None else {
            stamp: index for stamp, index in target.get("observed_detections", ())
        }
        for stamp, _, fruits in self.views:
            ignore = None
            if target is not None:
                if stamp == target["capture_stamp"]:
                    ignore = target["detection_index"]
                elif stamp in known:
                    ignore = known[stamp]
                else:
                    centre = target["centre_world"]
                    if moved_centre is not None and stamp == current_stamp:
                        centre = moved_centre
                    radius = target["diameter_m"] / 2
                    # Match the observed surface to the same 3D fruit. Keep
                    # every obstacle when more than one mask fits the target.
                    matches = [
                        index for index, class_name, points in fruits
                        if class_name == "tomato" and len(points) >= 8
                        and np.mean(np.abs(np.linalg.norm(points - centre, axis=1) - radius)
                                    <= 0.006) >= 0.8
                    ]
                    if len(matches) == 1:
                        ignore = matches[0]
            for index, class_name, points in fruits:
                source = dict(capture_stamp=stamp, detection_index=index)
                # The selected fruit alone is removed. Peduncles and main
                # stems remain obstacles even when their masks overlap it.
                if index == ignore and class_name == "tomato":
                    excluded.append(source)
                else:
                    clouds.append(points)
                    sources.extend([source] * len(points))
        tree = cKDTree(np.concatenate(clouds)) if clouds else None
        return tree, sources, excluded


def record_sweep(frame, reason=None, *, clearance_mm=None, **details):
    diag = frame.metadata.get("sweep_diagnostics")
    if diag is None:
        return
    diag["checks"] += 1
    previous = diag["minimum_clearance_mm"]
    if clearance_mm is not None and (previous is None or clearance_mm < previous):
        diag["minimum_clearance_mm"] = clearance_mm
    if reason is not None:
        diag["rejections"] += 1
        if len(diag["events"]) < 32:
            diag["events"].append(dict(reason=reason, clearance_mm=clearance_mm, **details))


def collision_check(frame, geometry, tool_matrix, degrees, cfg, **context):
    tree, sources, excluded = frame.metadata["tomato_sweep"]
    diag = frame.metadata.get("sweep_diagnostics")
    if diag is not None:
        diag["last_excluded_observations"] = excluded
    if tree is None:
        record_sweep(frame)
        return True, "no_registered_tomato_points", None
    points = geometry.points(degrees)
    world = points @ tool_matrix[:3, :3].T + tool_matrix[:3, 3]
    distances, nearest = tree.query(world)
    i = int(np.argmin(distances))
    limit = float(cfg["clearance_margin_m"])
    clearance = float(distances[i] - limit)
    if clearance <= 0:
        finger_points = len(geometry.vertices)
        part = "right_fingertip" if i < finger_points else "left_fingertip"
        record_sweep(
            frame, "occupied_sweep", part=part, distance_mm=round(float(distances[i]) * 1000, 2),
            required_mm=round(limit * 1000, 2), clearance_mm=round(clearance * 1000, 2),
            tool_point_m=world[i].round(5).tolist(),
            tomato_point_m=tree.data[nearest[i]].round(5).tolist(),
            obstacle=sources[nearest[i]], excluded_observations=excluded,
            servo_deg=np.asarray(degrees).round(2).tolist(), **context,
        )
        return False, "occupied_sweep", clearance
    record_sweep(frame, clearance_mm=round(clearance * 1000, 2))
    return True, "clear_of_registered_tomatoes", clearance
