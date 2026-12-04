"""D405 branch evidence and left/right geometry for the approached truss."""

import math
import numpy as np


DEFAULTS = dict(
    enabled=False,
    minimum_valid_fraction=0.50,
    minimum_support_fraction=0.25,
    minimum_confidence=0.25,
    minimum_valid_frames=10,
    minimum_support_frames=3,
    maximum_depth_difference_m=0.050,
    axis_match_m=0.015,
    axis_match_angle_deg=25.0,
    axis_min_length_m=0.012,
    axis_depth_gate_m=0.070,
    centre_deadband_px=6.0,
    shallow_view_deg=20.0,
    straight_length_m=0.060,
)


def locked_indices(frame, target_id):
    patrol = frame.metadata.get("patrol") or {}
    if target_id is None or patrol.get("target_id") != target_id:
        return set()
    pixels = np.asarray(patrol.get("fruit_pixels", ()), dtype=float)
    if pixels.size == 0:
        return set()
    detections = [(i, d) for i, d in enumerate(frame.detections)
                  if str(d.get("class_name", "")).casefold() == "tomato"]
    indices = set()
    for pixel in pixels:
        matches = [(float(np.linalg.norm(pixel - d["center"])), -float(d.get("confidence", 0.0)), i)
                   for i, d in detections]
        if matches:
            distance, _, i = min(matches)
            if distance <= 1.0:
                indices.add(i)
    return indices


def world_point(frame, pixel, depth):
    return (np.asarray(frame.intr.deproject(pixel, float(depth))) @ frame.t_map_camera[:3, :3].T
            + frame.t_map_camera[:3, 3])


def fruit_observations(frame, indices):
    """Cheap mask-depth anchors for the moving camera, independent of grasp fitting."""
    observations = []
    for i in sorted(indices):
        det = frame.detections[i]
        pixel = list(map(float, det["center"]))
        mask = det.get("mask")
        centre = None
        if mask is not None:
            values = frame.depth[::3, ::3][mask[::3, ::3]]
            values = values[np.isfinite(values) & (values > 0.06) & (values < 0.60)]
            if len(values) >= 8:
                near = np.percentile(values, 20)
                local = values[abs(values - near) <= 0.040]
                if len(local) >= 8:
                    depth = float(np.median(local))
                    x1, y1, x2, y2 = det["box"]
                    fx, fy = frame.intr[:2]
                    radius = float(np.clip(
                        0.5 * depth * min((x2 - x1) / fx, (y2 - y1) / fy), 0.008, 0.040
                    ))
                    centre = world_point(frame, pixel, depth + radius).tolist()
        observations.append(dict(index=i, pixel=pixel, centre=centre))
    return observations


def project_axis(axis, camera, intr):
    point, direction = np.asarray(axis)
    points = np.array([point - 0.04 * direction, point + 0.04 * direction])
    local = (points - camera[:3, 3]) @ camera[:3, :3]
    if np.min(local[:, 2]) <= 0.025:
        return None
    uv = np.asarray([intr.project(p) for p in local])
    if not np.isfinite(uv).all() or abs(uv[1, 1] - uv[0, 1]) < 4.0:
        return None
    return uv


def pixel_side(pixel, line, deadband_px):
    if line is None:
        return None
    left, right = line
    x = left[0] + (pixel[1] - left[1]) * (right[0] - left[0]) / (right[1] - left[1])
    delta = pixel[0] - x
    return "left" if delta < -deadband_px else "right" if delta > deadband_px else None


def world_side(point, front, intr, cfg):
    camera = np.asarray(front["camera"])
    local = (np.asarray(point) - camera[:3, 3]) @ camera[:3, :3]
    if local[2] <= 0.025:
        return None
    line = project_axis(front["axis"], camera, intr)
    return pixel_side(intr.project(local), line, cfg["centre_deadband_px"])


def front_metrics(fruits, camera, intr, axis, cfg):
    line = project_axis(axis, camera, intr)
    counts = dict(left=0, right=0)
    depths = dict(left=[], right=[])
    for fruit in fruits:
        side = pixel_side(fruit["pixel"], line, cfg["centre_deadband_px"])
        if side is not None:
            counts[side] += 1
            if fruit["centre"] is not None:
                local = (np.asarray(fruit["centre"]) - camera[:3, 3]) @ camera[:3, :3]
                if local[2] > 0:
                    depths[side].append(float(local[2]))
    medians = {side: float(np.median(values)) if values else None
               for side, values in depths.items()}
    gap = (abs(medians["left"] - medians["right"]) if all(depths.values()) else None)
    return dict(
        fruit_count=len(fruits), left=counts["left"], right=counts["right"],
        left_depth_count=len(depths["left"]), right_depth_count=len(depths["right"]),
        left_depth_m=medians["left"], right_depth_m=medians["right"],
        depth_difference_m=gap,
        passes=(len(fruits) >= 3 and min(counts.values()) > 0
                and max(counts.values()) <= 2 * min(counts.values())
                and gap is not None and gap <= cfg["maximum_depth_difference_m"]),
    )


def approach_sample(frame, target_id, cfg):
    fruits = fruit_observations(frame, locked_indices(frame, target_id))
    measured = [item["centre"] for item in fruits if item["centre"] is not None]
    if len(fruits) < 2 or len(measured) < 2:
        return None
    camera = frame.t_map_camera
    local = (np.asarray(measured) - camera[:3, 3]) @ camera[:3, :3]
    fruit_depth = float(np.median(local[:, 2]))
    pixels = np.asarray([fruit["pixel"] for fruit in fruits])
    lower, upper = pixels.min(axis=0), pixels.max(axis=0)
    axes = []
    for det in frame.detections:
        mask = det.get("mask")
        if (str(det.get("class_name", "")).casefold() != "peduncle" or mask is None
                or float(det.get("confidence", 0.0)) < cfg["minimum_confidence"]):
            continue
        rows, cols = np.nonzero(mask)
        central = ((cols >= lower[0]) & (cols <= upper[0])
                   & (rows >= lower[1] - 20) & (rows <= upper[1] + 20))
        if np.count_nonzero(central) < 6:
            continue
        stride = max(1, math.ceil(len(rows) / 160))
        rows, cols = rows[::stride], cols[::stride]
        depths = frame.depth[rows, cols]
        valid = (np.isfinite(depths) & (depths > 0.06)
                 & (abs(depths - fruit_depth) <= cfg["axis_depth_gate_m"]))
        if np.count_nonzero(valid) < 6:
            continue
        points = np.asarray([
            world_point(frame, [float(u), float(v)], z)
            for u, v, z in zip(cols[valid], rows[valid], depths[valid])
        ])
        centre = np.median(points, axis=0)
        _, singular, basis = np.linalg.svd(points - centre, full_matrices=False)
        direction = basis[0]
        if singular[0] < 1.7 * singular[1]:
            continue
        span = np.ptp((points - centre) @ direction)
        if span < cfg["axis_min_length_m"]:
            continue
        axis = np.array([centre, direction])
        metrics = front_metrics(fruits, camera, frame.intr, axis, cfg)
        if metrics["left"] and metrics["right"]:
            axes.append(dict(line=axis.tolist(), balanced=metrics["passes"]))
    return axes


def same_axis(a, b, cfg):
    p, u = np.asarray(a)
    q, v = np.asarray(b)
    return (abs(float(u @ v)) >= math.cos(math.radians(cfg["axis_match_angle_deg"]))
            and max(np.linalg.norm(np.cross(p - q, u)), np.linalg.norm(np.cross(p - q, v)))
            <= cfg["axis_match_m"])


def assess_front(frame, target_id, history, total, cfg, fit_centre):
    valid = len(history)
    total = max(total, valid)
    log = dict(total_frames=total, valid_frames=valid, supported_frames=0,
               valid_fraction=valid / max(1, total), support_fraction=0.0)
    if valid < cfg["minimum_valid_frames"] or log["valid_fraction"] < cfg["minimum_valid_fraction"]:
        return dict(reason="insufficient_valid_frames", diagnostics=log)
    observations = [(i, axis) for i, samples in enumerate(history) for axis in samples]
    if not observations:
        return dict(reason="no_central_axis", diagnostics=log)
    frame_indices = np.array([i for i, _ in observations])
    lines = np.asarray([axis["line"] for _, axis in observations])
    balanced_flags = np.array([axis["balanced"] for _, axis in observations])
    points, directions = lines[:, 0], lines[:, 1]
    cos_limit = math.cos(math.radians(cfg["axis_match_angle_deg"]))
    supports = []
    best_seed, best_mask, best_score = None, None, (-1, -1)
    for i, (point, direction) in enumerate(lines):
        offsets = points - point
        matches = ((abs(np.einsum("ij,j->i", directions, direction)) >= cos_limit)
                   & (np.linalg.norm(np.cross(offsets, direction), axis=1) <= cfg["axis_match_m"])
                   & (np.linalg.norm(np.cross(offsets, directions), axis=1) <= cfg["axis_match_m"]))
        frame_counts = np.bincount(frame_indices[matches], minlength=valid)
        matches &= frame_counts[frame_indices] == 1
        count = int(matches.sum())
        score = (count, int(np.count_nonzero(matches & balanced_flags)))
        supports.append(count)
        if score > best_score:
            best_seed, best_mask, best_score = i, matches, score
    support, balanced = best_score
    seed = lines[best_seed]
    log.update(supported_frames=support, support_fraction=support / valid, balanced_frames=balanced)
    if support < cfg["minimum_support_frames"] or log["support_fraction"] < cfg["minimum_support_fraction"]:
        return dict(reason="insufficient_axis_support", diagnostics=log)
    if any(n >= cfg["minimum_support_frames"] and n / valid >= cfg["minimum_support_fraction"]
           and not same_axis(seed, line, cfg) for n, line in zip(supports, lines)):
        return dict(reason="ambiguous_axis", diagnostics=log)
    if balanced < cfg["minimum_support_frames"]:
        return dict(reason="front_geometry_not_stable", diagnostics=log)
    reference_direction = np.asarray(seed)[1]
    reference_point = np.asarray(seed)[0]
    lines = lines[best_mask]
    directions = lines[:, 1]
    direction = np.mean([v if v @ reference_direction > 0 else -v for v in directions], axis=0)
    direction /= np.linalg.norm(direction)
    anchors = [np.asarray(line)[0] for line in lines]
    anchors = [point + ((reference_point - point) @ v) * v for point, v in zip(anchors, directions)]
    axis = [np.median(anchors, axis=0).tolist(), direction.tolist()]
    fruits = fruit_observations(frame, locked_indices(frame, target_id))
    for fruit in fruits:
        fruit["centre"] = fit_centre(fruit["index"])
    camera = frame.t_map_camera
    metrics = front_metrics(fruits, camera, frame.intr, axis, cfg)
    log.update(metrics)
    if not metrics["passes"]:
        return dict(reason="arrival_front_geometry_not_confirmed", diagnostics=log)
    return dict(reason="front_candidate", diagnostics=log, front=dict(
        camera=camera.tolist(), axis=axis, members=[p["centre"] for p in fruits if p["centre"] is not None],
    ))
