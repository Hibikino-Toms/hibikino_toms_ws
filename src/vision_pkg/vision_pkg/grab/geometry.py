"""Metric tomato-surface fitting and calibrated two-finger geometry."""

import math
import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from ee_grab_pkg.finger_tip import FingerTipKinematics
from vision_pkg.cutting.geometry import deproject, project


def rotation_y(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def grasp_roll_target(start, requested, limits):
    target = start + requested
    if limits[0] <= target <= limits[1]:
        return target
    candidates = [float(np.clip(start + offset, *limits)) for offset in (requested, -requested)]
    return max(candidates, key=lambda angle: abs(angle - start))


class FingerGeometry:
    """Parametric two-finger geometry from measured lengths and servo angles.

    Motion checks use fingertip boxes. Closing checks also cover the gap
    between both fingers, using the same horn and fingertip dimensions.
    """

    def __init__(self, cfg, mesh=None):
        self.cfg = cfg
        self.length = float(cfg["finger_length_m"])
        self.half_spacing = float(cfg["horn_half_spacing_m"])
        self.tip_kinematics = FingerTipKinematics(
            self.length,
            float(cfg.get("finger_tip_lateral_offset_m", 0.0)),
            float(cfg.get("finger_tip_gap_straight_m", 0.028)),
        )
        self.tip_size = np.asarray(cfg.get("finger_tip_box_m", [0.001, 0.003, 0.001]), float)
        self.tip_half_size = self.tip_size / 2.0
        self.tip_radius = float(np.linalg.norm(self.tip_half_size))
        self.vertices = (
            2 * np.indices((2, 2, 2)).reshape(3, -1).T - 1
        ) * self.tip_half_size
        self.depth = float(cfg["grasp_depth_m"])

    def gap(self, right_deg, left_deg, depth):
        if not self.cfg.get("entry_use_grasp_depth_gap"):
            # The real fingers are curved, so their opening at the grasp
            # section is approximated by the calibrated fingertip opening.
            return self.tip_kinematics.gap(right_deg, left_deg)
        span = 2 * self.half_spacing - float(self.cfg["finger_thickness_m"])
        for angle in self.tip_kinematics.opening_angles(right_deg, left_deg):
            outward, forward = self.tip_kinematics.displacement(angle)
            if forward < depth:
                return 0.0  # At least one finger no longer reaches the grasp plane.
            span += outward * (depth / forward)
        return max(0.0, span)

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
        """Estimate the inner tip gap from dimensions and measured angles (m)."""
        grip_depth = self.cfg["grasp_depth_m"] if depth is None else float(depth)
        return self.gap(float(degrees[1]), float(degrees[2]), grip_depth)

    def grasp_coordinates(self, tool, degrees, centre):
        roll = rotation_y(math.radians(degrees[0] - 180.0))
        local = (np.asarray(centre) - tool[:3, 3]) @ (tool[:3, :3] @ roll)
        local[1] -= float(self.cfg.get("horn_forward_m", 0.0))
        return local

    def can_grasp_at_pose(self, tool, degrees, centre, diameter, *,
                          sphere_radius=None, max_forward_error_m=None):
        """Check that the fruit centre is between the open fingers at a stopped pose."""
        x, y, z = self.grasp_coordinates(tool, degrees, centre)
        open_angles = self.tip_kinematics.opening_angles(*degrees[1:])
        reach = min(self.tip_kinematics.displacement(angle)[1] for angle in open_angles)
        if abs(x) > 0.008 or abs(z) > 0.010:
            return False
        minimum_depth = self.cfg["grasp_depth_m"] - 0.010
        maximum_depth = reach - 0.006
        if max_forward_error_m is not None:
            maximum_depth = min(maximum_depth, self.cfg["grasp_depth_m"] + max_forward_error_m)
        if minimum_depth <= y <= maximum_depth:
            return diameter + 2 * abs(x) <= self.measured_gap(degrees, depth=y)
        if sphere_radius is None or not 0 <= y < minimum_depth:
            return False
        # A fruit seated deeper than planned can still span both fingers
        # farther from the horns. Require a 4 mm band where the fitted fruit
        # fits the measured opening and both fingers can reach it when closed.
        for depth in np.linspace(minimum_depth, minimum_depth + 0.004, 3):
            if depth > reach - 0.006:
                return False
            chord_sq = sphere_radius**2 - (depth - y)**2 - z**2
            width = min(diameter, 2 * math.sqrt(max(0.0, chord_sq)))
            closing_gap = self.gap(*self.cfg["grasp_close_degrees"], depth)
            if (width < closing_gap + 2 * abs(x) + 0.002
                    or width + 2 * abs(x) > self.measured_gap(degrees, depth)):
                return False
        return True

    def tip_poses(self, degrees):
        """Yield the centre and rotation of each solid fingertip box."""
        roll = rotation_y(math.radians(float(degrees[0]) - 180.0))
        angles = self.tip_kinematics.opening_angles(*degrees[1:3])
        for a, side in zip(angles, (1.0, -1.0)):
            outward, forward = self.tip_kinematics.displacement(a)
            x = side * (self.half_spacing + outward)
            y = float(self.cfg.get("horn_forward_m", 0.0)) + forward
            centre = np.array([x, y, 0.0])
            in_plane = -side * a
            c, s = math.cos(in_plane), math.sin(in_plane)
            finger_rotation = np.array(
                [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
            )
            yield roll @ centre, roll @ finger_rotation

    def corners(self, poses):
        return np.vstack([self.vertices @ rotation.T + centre for centre, rotation in poses])

    def points(self, degrees):
        """Return box corners for projection, display, and extent calculations."""
        return self.corners(self.tip_poses(degrees))

    def nearest_obstacle(self, tree, poses, *, signed=False):
        """Find the closest obstacle to either solid box using local KD queries."""
        best = None
        for finger, (centre, rotation) in enumerate(poses):
            _, nearest = tree.query(centre)
            nearest_local = (tree.data[nearest] - centre) @ rotation
            upper_bound = np.linalg.norm(
                np.maximum(np.abs(nearest_local) - self.tip_half_size, 0.0)
            )
            # The nearest centre point gives an upper bound for box distance.
            # Outside this ball no point can beat it, by the triangle inequality.
            radius = upper_bound + self.tip_radius + 1e-12
            indices = tree.query_ball_point(centre, radius)
            local = (tree.data[indices] - centre) @ rotation
            clamped = np.clip(local, -self.tip_half_size, self.tip_half_size)
            distances = np.linalg.norm(local - clamped, axis=1)
            if signed:
                distances += np.minimum(0.0, np.max(np.abs(local) - self.tip_half_size, axis=1))
            i = int(np.argmin(distances))
            if best is None or distances[i] < best[0]:
                best = distances[i], indices[i], finger, clamped[i] @ rotation.T + centre
        return best

    def near_tips(self, points, poses, margin):
        """Match observed points to the solid boxes for robot point removal."""
        near = np.zeros(len(points), dtype=bool)
        for centre, rotation in poses:
            local = (points - centre) @ rotation
            outside = np.maximum(np.abs(local) - self.tip_half_size, 0.0)
            near |= np.sum(outside**2, axis=1) < margin**2
        return near

    def shaft_clearance(self, tree, tool, degrees, margin):
        """Distance from observed surfaces to the two horn-to-tip segments."""
        roll = rotation_y(math.radians(degrees[0] - 180.0))
        horn_y = float(self.cfg.get("horn_forward_m", 0.0))
        radius = float(self.cfg["finger_thickness_m"]) / 2
        closest = None
        for side, (tip, _) in zip((1., -1.), self.tip_poses(degrees)):
            horn = roll @ [side * self.half_spacing, horn_y, 0.]
            start, end = np.array([horn, tip]) @ tool[:3, :3].T + tool[:3, 3]
            axis = end - start
            length_sq = float(axis @ axis)
            indices = tree.query_ball_point((start + end) / 2, math.sqrt(length_sq) / 2 + radius + margin)
            if not indices:
                continue
            points = tree.data[indices]
            along = np.clip((points - start) @ axis / length_sq, 0., 1.)
            centres = start + along[:, None] * axis
            distances = np.linalg.norm(points - centres, axis=1) - radius
            i = int(np.argmin(distances))
            if distances[i] <= margin and (closest is None or distances[i] < closest[0]):
                closest = distances[i], indices[i], int(side < 0), centres[i]
        return closest


class FruitShapeError(ValueError):
    """The depth points do not support a usable 3D fruit centre."""


def red_surface_mask(frame, cfg):
    """Select red body pixels for RGB-D measurements of ripe fruit."""
    thresholds = cfg.get("ripe_surface_hsv")
    if thresholds is None or not cfg.get("require_ripe", True):
        return None
    rgb = frame.rgb
    if rgb is None or rgb.shape != (*frame.depth.shape, 3):
        raise FruitShapeError("aligned RGB required for red fruit surface")
    hue, saturation, value = cv2.split(cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV))
    return (((hue <= thresholds["hue_low_max"]) | (hue >= thresholds["hue_high_min"]))
            & (saturation >= thresholds["min_saturation"])
            & (value >= thresholds["min_value"]))


def surface_detection(detection, red_surface):
    if red_surface is None or detection.get("mask") is None:
        return detection
    return dict(detection, mask=detection["mask"] & red_surface)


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


def is_stem_detection(detection):
    return (str(detection.get("class_name", "")).casefold() in ("peduncle", "main-stem")
            and detection.get("mask") is not None)


class TomatoObstacles:
    """Keep each registered tomato surface separate until the target is known."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.views = []
        self.stem_views = []

    def clear(self):
        self.views.clear()
        self.stem_views.clear()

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
            # A narrow stem can vanish with the coarser fruit sampling stride.
            points = frame.points(mask=mask, stride=8 if class_name == "tomato" else 2)
            if len(points):
                # Keep voxel samples per fruit so an overlap between masks
                # cannot remove the neighbour's points along with the target.
                _, indices = np.unique(
                    np.floor(points / 0.001).astype(np.int32), axis=0, return_index=True
                )
                fruits.append((index, class_name, points[indices]))
        self.views.append((frame.stamp, pose, fruits))
        self.views = self.views[-self.cfg["max_views"]:]
        self.add_stem_frame(frame)

    def add_stem_frame(self, frame):
        if any(seen == frame.stamp for seen, _ in self.stem_views):
            return
        stems = []
        detections = [(index, det) for index, det in enumerate(frame.detections)
                      if is_stem_detection(det)]
        if not detections:
            return
        red = frame.metadata.get("stem_red_surface")
        if red is None and getattr(frame, "rgb", None) is not None:
            red = red_surface_mask(frame, self.cfg)
        for index, detection in detections:
            name = detection["class_name"].casefold()
            mask = detection["mask"]
            parts = [(mask, False)]
            if name == "peduncle" and red is not None:
                parts = [(mask & ~red, False), (mask & red, True)]
            for part, fruit_coloured in parts:
                points = frame.points(mask=part, stride=2)
                if len(points):
                    stems.append((index, name, points, fruit_coloured))
        if stems:
            self.stem_views = sorted([*self.stem_views, (frame.stamp, stems)])[-32:]

    def stems(self, stamp, max_age):
        """Do not erase positive stem evidence when a later frame misses it."""
        return [
            (dict(capture_stamp=seen, detection_index=i, class_name=name,
                  fruit_coloured=fruit_coloured), points)
            for seen, entries in self.stem_views if 0 <= stamp - seen <= max_age
            for i, name, points, fruit_coloured in entries
        ]

    def for_target(self, target=None, *, moved_centre=None, current_stamp=None, surface_radius_m=None):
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
                    radius = surface_radius_m if surface_radius_m is not None else target["diameter_m"] / 2
                    # A fitted sphere represents the held surface more closely
                    # than the roll-dependent grip width. Allow its fit residual
                    # as well as the same 6 mm cross-view pose/depth allowance.
                    surface_gate = 0.009 if surface_radius_m is not None else 0.006
                    # Match the observed surface to the same 3D fruit. Keep
                    # every obstacle when more than one mask fits the target.
                    matches = [
                        index for index, class_name, points in fruits
                        if class_name == "tomato" and len(points) >= 8
                        and np.mean(np.abs(np.linalg.norm(points - centre, axis=1) - radius)
                                    <= surface_gate) >= 0.8
                    ]
                    if len(matches) == 1:
                        ignore = matches[0]
            for index, class_name, points in fruits:
                # The selected fruit alone is removed. Peduncles and main
                # stems remain obstacles even when their masks overlap it.
                if index == ignore and class_name == "tomato":
                    excluded.append(dict(capture_stamp=stamp, detection_index=index))
                else:
                    clouds.append(points)
                    source = dict(capture_stamp=stamp, detection_index=index, class_name=class_name)
                    sources.extend([source] * len(points))
        tree = cKDTree(np.concatenate(clouds)) if clouds else None
        return tree, sources, excluded


def stem_in_grasp(frame, geometry, tool, degrees, cfg, *, include_neighbours=False,
                  target_centre=None, target_radius=None):
    """Check the space swept and enclosed by both fingers as they close."""
    stems = frame.metadata.get("grasp_stems", ()) if cfg.get("entry_check_finger_shafts") else ()
    sweep = frame.metadata.get("tomato_sweep") if include_neighbours else None
    if not stems and sweep is None:
        return None
    # Work in hand coordinates before roll. Bound the closing fan at each
    # forward distance from the horn instead of sweeping a full-width box.
    to_world = tool[:3, :3] @ rotation_y(math.radians(degrees[0] - 180.0))
    margin = cfg.get("grasp_stem_margin_m", 0.005)
    horn_y = float(geometry.cfg.get("horn_forward_m", 0.0))
    open_angles = geometry.tip_kinematics.opening_angles(*degrees[1:])
    close_angles = geometry.tip_kinematics.opening_angles(*cfg["grasp_close_degrees"])
    offsets = [[geometry.tip_kinematics.displacement(a) for a in np.linspace(start, end, 9)]
               for start, end in zip(open_angles, close_angles)]
    reach = max(y for finger in offsets for _, y in finger)
    pad_x = margin + geometry.tip_half_size[0]
    pad_y = margin + geometry.tip_half_size[1]
    pad_z = margin + geometry.tip_half_size[2]
    def hits_in_grasp(points):
        local = (points - tool[:3, 3]) @ to_world
        y = local[:, 1] - horn_y
        hits = np.flatnonzero(
            (y >= -pad_y) & (y <= reach + pad_y)
            & (np.abs(local[:, 2]) <= pad_z)
        )
        for side, finger in zip((1, -1), offsets):
            if not len(hits):
                break
            width, distance = np.asarray(finger).T
            fraction = np.clip(y[hits, None] / np.maximum(distance, 1e-6), 0.0, 1.0)
            outer_edge = geometry.half_spacing + np.maximum(0, fraction * width).max(axis=1)
            hits = hits[side * local[hits, 0] <= outer_edge + pad_x]
        return hits

    for source, points in reversed(stems):
        hits = hits_in_grasp(points)
        if (len(hits) and source.get("fruit_coloured")
                and target_centre is not None and target_radius is not None):
            # A peduncle mask can include the target's red skin when the fingers
            # hide its outline. Keep the branch points and red points off the
            # confirmed target surface.
            residual = np.abs(np.linalg.norm(points[hits] - np.asarray(target_centre), axis=1)
                              - target_radius)
            hits = hits[residual > cfg.get("entry_surface_gate_m", 0.008)]
        if len(hits):
            return dict(obstacle=source, points=int(len(hits)),
                        tomato_point_m=points[hits[0]].round(5).tolist())
    if sweep is not None and sweep[0] is not None:
        tree, sources, _ = sweep
        mid = tool[:3, 3] + to_world[:, 1] * (horn_y + reach / 2.)
        half_width = geometry.half_spacing + max(abs(x) for finger in offsets for x, _ in finger)
        radius = np.linalg.norm([half_width + pad_x, reach / 2. + pad_y, pad_z])
        neighbours = [i for i in tree.query_ball_point(mid, radius)
                      if sources[i]["class_name"] == "tomato"]
        if neighbours:
            hits = hits_in_grasp(tree.data[neighbours])
            if len(hits):
                first = neighbours[hits[0]]
                return dict(obstacle=sources[first], points=int(len(hits)),
                            tomato_point_m=tree.data[first].round(5).tolist())
    return None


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


def collision_check(frame, geometry, tool_matrix, degrees, cfg, *, allow_tip_contact=False, **context):
    tree, sources, excluded = frame.metadata["tomato_sweep"]
    diag = frame.metadata.get("sweep_diagnostics")
    if diag is not None:
        diag["last_excluded_observations"] = excluded
    if tree is None:
        record_sweep(frame)
        return True, "no_registered_tomato_points", None
    rotation, translation = tool_matrix[:3, :3], tool_matrix[:3, 3]
    poses = ((rotation @ centre + translation, rotation @ basis)
             for centre, basis in geometry.tip_poses(degrees))
    allowance = cfg.get("entry_tip_contact_allowance_m", 0.0) if allow_tip_contact else 0.0
    margin = float(cfg["clearance_margin_m"])
    limit = -allowance if allowance else margin
    distance, nearest, finger, tool_point = geometry.nearest_obstacle(tree, poses, signed=bool(allowance))
    if cfg.get("entry_check_finger_shafts") and context.get("path") in (
            "entry", "continuous_entry", "entry_ee_sweep", "stopped_xy_revalidation", "entry_staging"):
        shaft = geometry.shaft_clearance(tree, tool_matrix, degrees, margin)
        if shaft is not None:
            distance, nearest, finger, tool_point = shaft
            part = ("right_finger_shaft", "left_finger_shaft")[finger]
            record_sweep(frame, "occupied_finger_shaft", part=part,
                         clearance_mm=round(float(distance - margin) * 1000, 2),
                         tool_point_m=tool_point.round(5).tolist(),
                         tomato_point_m=tree.data[nearest].round(5).tolist(),
                         obstacle=sources[nearest], **context)
            return False, "occupied_finger_shaft", float(distance - margin)
    clearance = float(distance - margin)
    if distance <= limit:
        part = ("right_fingertip", "left_fingertip")[finger]
        record_sweep(
            frame, "occupied_sweep", part=part, distance_mm=round(float(distance) * 1000, 2),
            required_mm=round(limit * 1000, 2), clearance_mm=round(clearance * 1000, 2),
            tool_point_m=tool_point.round(5).tolist(),
            tomato_point_m=tree.data[nearest].round(5).tolist(),
            obstacle=sources[nearest], excluded_observations=excluded,
            servo_deg=np.asarray(degrees).round(2).tolist(), **context,
        )
        return False, "occupied_sweep", clearance
    if diag is not None and allowance and clearance <= 0:
        diag["tolerated_tip_contacts"] = diag.get("tolerated_tip_contacts", 0) + 1
    record_sweep(frame, clearance_mm=round(clearance * 1000, 2))
    return True, "clear_of_registered_tomatoes", clearance
