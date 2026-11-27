"""Metric surface fitting and CAD-derived finger geometry."""

import math
import struct
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree


def rotation_y(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


class FingerGeometry:
    def __init__(self, cfg, mesh):
        self.cfg = cfg
        with Path(mesh).open("rb") as f:
            f.read(80)
            count = struct.unpack("<I", f.read(4))[0]
            dtype = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
            faces = np.fromfile(f, dtype, count=count)
        if len(faces) != count:
            raise ValueError("incomplete finger mesh")
        self.vertices = np.unique(faces["v"].reshape(-1, 3), axis=0) * 0.001
        self.profile = self.vertices[:, :2]
        self.pad_vertices = self.vertices.copy()
        self.pad_vertices[:, 1] -= cfg.get("cushion_thickness_m", 0.0)

    def gap(self, right_deg, left_deg, depth):
        # The STL horn is centred at local (0,0); local X is finger length.
        edges = []
        for angle, side in ((180 - right_deg, 1), (left_deg - 180, -1)):
            a = math.radians(angle)
            x, y = self.profile.T
            forward = x * math.cos(a) - y * math.sin(a)
            lateral = x * math.sin(a) + y * math.cos(a)
            slab = abs(forward - depth) < 0.0025
            if not np.any(slab):
                # Intersect mesh triangle edges for a thin grip plane.
                nearest = np.argsort(abs(forward - depth))[:16]
                slab = np.zeros(len(x), bool)
                slab[nearest] = True
            edges.append(self.cfg["horn_half_spacing_m"] + float(lateral[slab].min()))
        return sum(edges) - 2 * self.cfg.get("cushion_thickness_m", 0.0)

    def opening(self, diameter, depth=None, margin=None):
        depths = [self.cfg["grasp_depth_m"], 0.050, 0.060, 0.030]
        valid = [d for d in depths if self.gap(192.0, 168.0, d) < diameter - 0.002]
        if not valid:
            raise ValueError("fruit too small for closed finger envelope")
        self.depth = valid[0] if depth is None else float(depth)
        if self.gap(192.0, 168.0, self.depth) >= diameter - 0.002:
            raise ValueError("updated fruit cannot be grasped at locked grip plane")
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
        points = []
        for angle, side in ((180 - degrees[1], 1), (degrees[2] - 180, -1)):
            a = math.radians(angle)
            x, y, z = np.vstack((self.vertices, self.pad_vertices)).T
            p = np.column_stack(
                (
                    side
                    * (
                        self.cfg["horn_half_spacing_m"]
                        + x * math.sin(a)
                        + y * math.cos(a)
                    ),
                    x * math.cos(a) - y * math.sin(a) + self.cfg["horn_forward_m"],
                    z - 0.002,
                )
            )
            points.append(p)
        body = []
        for box_index, (lower, upper) in enumerate(self.cfg["body_boxes_m"]):
            grid = [
                np.linspace(lo, hi, max(2, math.ceil((hi - lo) / 0.004) + 1))
                for lo, hi in zip(lower, upper)
            ]
            for axis in range(3):
                others = [i for i in range(3) if i != axis]
                for face in (lower[axis], upper[axis]):
                    for u in grid[others[0]]:
                        for v in grid[others[1]]:
                            p = np.zeros(3)
                            p[axis] = face
                            p[others] = [u, v]
                            if box_index == 0:
                                p = rotation_y(math.radians(degrees[0] - 180)) @ p
                            body.append(p)
        # Fingers, their servos and the front hub roll. Camera, rear roll
        # motor and wrist connector remain fixed.
        rotating = np.vstack(points) @ rotation_y(math.radians(degrees[0] - 180)).T
        return np.vstack([rotating, np.asarray(body)])


def fit_fruit(frame, detection, cfg):
    mask = detection.get("mask")
    if mask is None:
        raise ValueError("fruit segmentation mask required")
    import cv2

    mask = cv2.erode(mask.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    v, u = np.nonzero(mask)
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
    stride = max(1, len(depth) // 1200)
    if hasattr(frame, "ray_grid"):
        points = frame.ray_grid()[v[::stride], u[::stride]] * depth[::stride, None]
    else:
        points = np.array([
            frame.intr.deproject([a, b], d)
            for a, b, d in zip(u[::stride], v[::stride], depth[::stride])
        ])
    centre0 = np.median(points, axis=0)
    centre0[2] += 0.02
    lo, hi = 0.005, 0.100
    fit = least_squares(
        lambda x: np.linalg.norm(points - x[:3], axis=1) - x[3],
        np.r_[centre0, (lo + hi) / 2],
        bounds=(np.r_[centre0 - 0.08, lo], np.r_[centre0 + 0.08, hi]),
        loss="soft_l1",
        f_scale=0.002,
    )
    estimated_diameter = 2 * float(fit.x[3])
    if not cfg["minimum_diameter_m"] <= estimated_diameter <= cfg["maximum_diameter_m"]:
        raise ValueError(
            "sphere-fit diameter %.1fmm outside configured %.1f-%.1fmm range; "
            "partial mask or weak surface curvature may have biased the fit"
            % (
                1000.0 * estimated_diameter,
                1000.0 * cfg["minimum_diameter_m"],
                1000.0 * cfg["maximum_diameter_m"],
            )
        )
    residual = np.median(abs(fit.fun))
    centre = fit.x[:3]
    radius = fit.x[3]
    if residual > cfg["maximum_sphere_fit_error_m"] or centre[2] < np.median(depth):
        raise ValueError("fruit shape/depth fit inconsistent")
    return dict(
        centre=centre,
        diameter=2 * radius,
        front=np.percentile(depth, 10),
        uncertainty=max(float(residual), cfg["position_uncertainty_m"]),
        pixels=[float(np.median(u)), float(np.median(v))],
    )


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
            if str(detection.get("class_name", "")).casefold() != "tomato" or mask is None:
                continue
            points = frame.points(mask=mask, stride=8)
            if len(points):
                # Keep voxel samples per fruit so an overlap between masks
                # cannot remove the neighbour's points along with the target.
                _, indices = np.unique(
                    np.floor(points / 0.001).astype(np.int32), axis=0, return_index=True
                )
                fruits.append((index, points[indices]))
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
                        index for index, points in fruits if len(points) >= 8
                        and np.mean(np.abs(np.linalg.norm(points - centre, axis=1) - radius)
                                    <= 0.006) >= 0.8
                    ]
                    if len(matches) == 1:
                        ignore = matches[0]
            for index, points in fruits:
                source = dict(capture_stamp=stamp, detection_index=index)
                if index == ignore:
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
    limit = (
        cfg["clearance_margin_m"] + cfg["position_uncertainty_m"]
        + 0.0025 + math.sqrt(3) * 0.001
    )
    clearance = float(distances[i] - limit)
    if clearance <= 0:
        finger_points = len(geometry.vertices) * 2
        part = ("right_finger" if i < finger_points else
                "left_finger" if i < 2 * finger_points else "body")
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
