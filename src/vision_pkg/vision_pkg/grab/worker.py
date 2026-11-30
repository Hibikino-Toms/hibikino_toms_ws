"""Image and path calculations executed in a process with no ROS or motor I/O."""

import math
import signal
import time
from dataclasses import replace
import cv2
import numpy as np
from scipy.spatial import cKDTree

from arm_controller_pkg.modules.ik_solver_arm3 import InverseKinematicsSolver
from vision_pkg.hook.cut_intrinsics import camera_model
from vision_pkg.hook.mapping import Evidence
from .geometry import FingerGeometry, TomatoObstacles, fit_fruit, collision_check, rotation_y
from .planner import (
    ENTRY_IK_MAX_JOINT_STEP_RAD, plan_entry, certify_deployment, certify_waypoints,
    plan_retreat, tool_pose,
)


def pack_frame(frame):
    intr = frame.intr
    spec = getattr(intr, "intrinsics", None)
    camera = None if spec is None else (
        spec.width, spec.height, tuple(intr), str(spec.model), tuple(spec.coeffs)
    )
    return replace(frame, intr=tuple(intr)), camera


_context = None


def initialize(cfg, mesh, robot):
    global _context
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    cv2.setNumThreads(1)
    _context = PlanningContext(cfg, mesh, robot)


def execute(scene, op, packed, args):
    frame = None if packed is None else packed[0]
    diagnostics = dict(
        operation=op, scene=scene, capture_stamp=None if frame is None else frame.stamp,
        frame_id=None if frame is None else frame.frame_id,
        checks=0, rejections=0, minimum_clearance_mm=None,
        last_excluded_observations=[], events=[],
    )
    if frame is not None:
        frame.metadata["sweep_diagnostics"] = diagnostics
    try:
        return _context.execute(scene, op, packed, args), None, diagnostics
    except ValueError as exc:
        return None, str(exc), diagnostics


class PlanningContext:
    def __init__(self, cfg, mesh, robot):
        self.cfg, self.robot = cfg, robot
        self.geometry = FingerGeometry(cfg, mesh)
        self.solver = InverseKinematicsSolver(dict(
            robot["ik_solver_params"], joint_limits_deg=robot["joint_limits_deg"]
        ))
        evidence_cfg = dict(fusion_window_sec=120.0, max_views=8, perception={})
        self.evidence = Evidence(evidence_cfg)
        self.tomato_obstacles = TomatoObstacles(evidence_cfg)
        self.scene = None

    def gap_axis_camera(self, roll_deg):
        """Return the finger-gap direction in D405 optical coordinates."""
        camera_to_tool = np.asarray(
            self.robot["target"]["camera_to_end_effector"], dtype=float
        )[:3, :3]
        gap_tool = rotation_y(math.radians(float(roll_deg) - 180.0)) @ np.array(
            [1.0, 0.0, 0.0]
        )
        return camera_to_tool.T @ gap_tool

    def execute(self, scene, op, packed, args):
        if op == "retreat":
            q, y, z, entry_start = args
            return plan_retreat(q, y, z, self.solver, self.robot, self.cfg, entry_start)
        if scene != self.scene:
            self.evidence.clear()
            self.tomato_obstacles.clear()
            self.scene = scene
        frame, camera = packed
        if camera is not None:
            frame.intr = camera_model(*camera)
        if op == "fusion":
            return self.fuse_frame(frame, *args)
        self.tomato_obstacles.add(frame)
        frame.metadata["evidence"] = self.evidence
        if op == "deploy":
            q, y, z, current, goal, fruit_reference = args
            frame.metadata["tomato_sweep"] = self.tomato_obstacles.for_target(fruit_reference)
            return certify_deployment(frame, q, y, z, self.solver, self.geometry,
                                      current, goal, self.robot["target"], self.cfg)
        if op == "orbit":
            from arm_controller_pkg.modules.patrol_view import camera_pose, orbit

            q, y, z, centre, front, angle, degrees, fruit_reference = args
            frame.metadata["tomato_sweep"] = self.tomato_obstacles.for_target(fruit_reference)
            target = self.robot["target"]
            if front is None:
                front = camera_pose(self.solver, q, y, z, target, camera_height=None)
            joints = orbit(self.solver, q, y, z, target, centre, front, angle, dict(
                minimum_view_distance_m=0.07, maximum_view_distance_m=0.5,
                maximum_view_displacement_m=0.2,
            ))
            route = [dict(joints=waypoint, z_m=z) for waypoint in joints]
            if not route:
                raise ValueError("empty reobservation path")
            certify_waypoints(frame, route, y, self.solver, self.geometry,
                              degrees, target, self.cfg, view_angle_deg=float(angle))
            return route, front
        if op == "analyse":
            return self.analyse(frame, *args)
        if op == "entry":
            return self.update_entry(frame, *args)
        raise ValueError("unknown grab worker operation")

    def analyse(self, frame, control, truss_centres, excluded, preferred_target=None,
                deferred=(), prefer_front=False):
        truss_centres = list(truss_centres)
        excluded = list(excluded)
        metadata = {
            k: v for k, v in frame.metadata.items()
            if k not in ("evidence", "sweep_diagnostics")
        }
        group = control.get("target_group") or {}
        box = group.get("box")
        candidates = []
        errors = []
        ripe_errors = []
        fallback_world = None
        visible = unknown = ripe_available = 0
        deferred_reference = None
        truss_members = []
        for i, d in enumerate(frame.detections):
            if str(d.get("class_name", "")).lower() != "tomato":
                continue
            u, v = d["center"]
            if preferred_target is None and box and not (box[0] <= u <= box[2] and box[1] <= v <= box[3]):
                continue
            visible += 1
            ripeness = d.get("ripeness") or {}
            if ripeness.get("is_ripe") is None:
                unknown += 1
            is_ripe = bool(ripeness.get("ripe", ripeness.get("is_ripe", False)))
            try:
                ee_degrees = frame.metadata.get("ee_degrees") or [180.0, 180.0, 180.0]
                fruit = fit_fruit(
                    frame, d, self.cfg, self.gap_axis_camera(ee_degrees[0])
                )
                world = (
                    fruit["centre"] @ frame.t_map_camera[:3, :3].T
                    + frame.t_map_camera[:3, 3]
                )
                truss_members.append(world)
                if self.cfg.get("require_ripe", True) and not is_ripe:
                    continue
                if (
                    preferred_target is None and truss_centres
                    and min(np.linalg.norm(world - np.array(p)) for p in truss_centres)
                    > self.cfg["truss_member_gate_m"]
                ):
                    continue
                if not truss_centres and box is None:
                    raise ValueError("approached truss lost")
                if any(
                    np.linalg.norm(world - np.array(p))
                    < self.cfg["completed_fruit_gate_m"]
                    for p in excluded
                ):
                    continue
                if not self.cfg.get("require_ripe", True) or is_ripe:
                    ripe_available += 1
                reference = dict(
                    centre_world=world.tolist(), diameter_m=fruit["diameter"],
                    detection_index=i, capture_stamp=frame.stamp,
                )
                if any(np.linalg.norm(world - point) < self.cfg["completed_fruit_gate_m"]
                       for point in deferred):
                    deferred_reference = reference
                    continue
                candidates.append((fruit["front"], fruit, reference))
                if not truss_centres:
                    truss_centres.append(world.tolist())
            except ValueError as exc:
                errors.append(str(exc))
                if is_ripe:
                    ripe_errors.append(str(exc))
                # This approximate near-surface anchor is only for a bounded
                # camera re-view. It is never used to plan a grasp.
                if fallback_world is None and d.get("mask") is not None:
                    try:
                        anchor = self.reobserve_anchor(frame, d)
                        if anchor is not None:
                            fallback_world = (
                                anchor @ frame.t_map_camera[:3, :3].T
                                + frame.t_map_camera[:3, 3]
                            )
                    except (ValueError, IndexError):
                        pass
        truss_centre_world = (
            np.median(np.asarray(truss_members), axis=0).tolist()
            if truss_members else None
        )
        if preferred_target is not None:
            preferred = np.asarray(preferred_target, dtype=float)
            candidates = [
                candidate for candidate in candidates
                if np.linalg.norm(np.asarray(candidate[2]["centre_world"]) - preferred)
                <= self.cfg["replan_target_gate_m"]
            ]
            if len(candidates) != 1:
                return dict(
                    reason="fruit association ambiguous after entry recovery" if candidates
                    else "fruit not associated after entry recovery",
                    centre_world=preferred.tolist(),
                    metadata=metadata,
                    truss_centres=truss_centres,
                    truss_center_world=truss_centre_world,
                )
        if not candidates:
            return dict(
                reason=(
                    "no feasible untried fruit; visible ripe fruit deferred"
                    if deferred_reference is not None
                    else "ripeness_or_visibility_unknown"
                    if unknown or not visible
                    else "no_confirmed_ripe_fruit"
                    if self.cfg.get("require_ripe", True) and ripe_available == 0 and not ripe_errors
                    else ";".join(ripe_errors or errors)
                ),
                metadata=metadata,
                truss_centres=truss_centres,
                truss_center_world=truss_centre_world,
                fruit_reference=deferred_reference,
                reobserve_world=(
                    deferred_reference["centre_world"] if deferred_reference is not None
                    else None if fallback_world is None else fallback_world.tolist()
                ),
            )
        # Order by distance to the near surface. Only the highest fruit can
        # take precedence over this order, at the start of each selection.
        candidates.sort(key=lambda v: v[0])
        if preferred_target is None and not prefer_front:
            highest = max(range(len(candidates)), key=lambda i: candidates[i][2]["centre_world"][2])
            candidates.insert(0, candidates.pop(highest))
        best_reference = candidates[0][2]
        tracker = control["tracker"]
        failed = []
        for _, fruit, reference in candidates:
            frame.metadata["tomato_sweep"] = self.tomato_obstacles.for_target(reference)
            try:
                plan = plan_entry(
                    frame,
                    fruit,
                    tracker["joints"],
                    tracker["y_m"],
                    tracker["z_m"],
                    self.solver,
                    self.geometry,
                    self.robot["target"],
                    self.cfg,
                    target_detection_index=reference["detection_index"],
                )
                plan["fruit_selection"] = (
                    "same_fruit_replan" if preferred_target is not None
                    else "nearest_feasible" if prefer_front or failed
                    else "highest_fruit"
                )
                return dict(
                    plan=plan,
                    fruit_index=reference["detection_index"],
                    fruit_reference=reference,
                    metadata=metadata,
                    truss_centres=truss_centres,
                    truss_center_world=truss_centre_world,
                )
            except ValueError as exc:
                failed.append(str(exc))
        return dict(
            reason=";".join(failed),
            centre_world=best_reference["centre_world"],
            fruit_reference=best_reference,
            metadata=metadata,
            truss_centres=truss_centres,
            truss_center_world=truss_centre_world,
        )

    def reobserve_anchor(self, frame, detection):
        """Approximate camera-frame fruit centre for view selection only."""
        mask = detection.get("mask")
        if mask is None:
            return None
        v, u = np.nonzero(mask)
        if not len(u):
            return None
        depth = frame.depth[v, u]
        valid = np.isfinite(depth) & (depth > 0.06) & (depth < 0.6)
        if valid.sum() < 20:
            return None
        near = float(np.percentile(depth[valid], 20))
        keep = valid & (np.abs(depth - near) < self.cfg["maximum_depth_spread_m"])
        if keep.sum() < 20:
            return None
        pixel = [float(np.median(u[keep])), float(np.median(v[keep]))]
        surface_depth = float(np.median(depth[keep]))
        anchor = np.asarray(frame.intr.deproject(pixel, surface_depth), dtype=float)
        anchor[2] += float(self.cfg.get("reobserve_surface_to_centre_m", 0.020))
        return anchor

    def map_frame(self, frame, degrees):
        started = time.perf_counter()
        profile = {
            "cad_point_generation_ms": 0.0,
            "image_projection_ms": 0.0,
            "color_depth_extraction_ms": 0.0,
            "kdtree_matching_ms": 0.0,
            "cad_point_count": 0,
            "projected_point_count": 0,
            "roi_pixel_count": 0,
            "candidate_point_count": 0,
            "self_point_count": 0,
            "exit_reason": "complete",
        }

        def finish(mapped, reason=None):
            profile["total_ms"] = (time.perf_counter() - started) * 1000.0
            if reason is not None:
                profile["exit_reason"] = reason
            measured = sum(profile[name] for name in (
                "cad_point_generation_ms", "image_projection_ms",
                "color_depth_extraction_ms", "kdtree_matching_ms",
            ))
            profile["other_ms"] = max(0.0, profile["total_ms"] - measured)
            mapped.metadata["map_frame_profile_ms"] = profile
            return mapped, profile

        if degrees is None:
            return finish(frame, "no_servo_angles")
        # Remove only measured robot-colour pixels close to the calibrated
        # current CAD. Their rays become unknown, never free behind the hand.
        # Project the current EE CAD into the image and inspect only its
        # calibrated footprint. A full-frame Python deprojection loop was the
        # dominant latency in the Orin timing capture (1.4-1.6s per frame).
        started_stage = time.perf_counter()
        camera_rotation = np.array(self.robot["target"]["camera_to_end_effector"])[
            :3, :3
        ]
        hand = self.geometry.points(degrees)
        profile["cad_point_generation_ms"] = (time.perf_counter() - started_stage) * 1000.0
        profile["cad_point_count"] = int(len(hand))

        started_stage = time.perf_counter()
        camera_points = (
            hand + np.array(self.cfg["j3_to_horn_m"])
            - np.array([
                self.cfg.get("camera_depth_origin_x_m", 0.0),
                0.0,
                self.cfg["camera_height_m"],
            ])
        ) @ camera_rotation
        visible = (camera_points[:, 2] > 0.02) & np.isfinite(camera_points).all(axis=1)
        profile["projected_point_count"] = int(np.count_nonzero(visible))
        if not visible.any():
            profile["image_projection_ms"] = (time.perf_counter() - started_stage) * 1000.0
            return finish(frame, "no_visible_cad_points")
        uv = np.array([frame.intr.project(point) for point in camera_points[visible]])
        uv = uv[np.isfinite(uv).all(axis=1)]
        if not len(uv):
            profile["image_projection_ms"] = (time.perf_counter() - started_stage) * 1000.0
            return finish(frame, "projection_invalid")
        margin = 64
        height, width = frame.depth.shape
        x0 = max(0, int(np.floor(uv[:, 0].min())) - margin)
        x1 = min(width, int(np.ceil(uv[:, 0].max())) + margin + 1)
        y0 = max(0, int(np.floor(uv[:, 1].min())) - margin)
        y1 = min(height, int(np.ceil(uv[:, 1].max())) + margin + 1)
        profile["image_projection_ms"] = (time.perf_counter() - started_stage) * 1000.0
        if x0 >= x1 or y0 >= y1:
            return finish(frame, "projected_roi_outside_image")

        started_stage = time.perf_counter()
        hsv = cv2.cvtColor(frame.rgb[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
        colour = (
            (hsv[:, :, 0] >= 80) & (hsv[:, :, 0] <= 125) & (hsv[:, :, 1] > 75)
        ) | ((hsv[:, :, 1] < 55) & (hsv[:, :, 2] > 120))
        depth_region = frame.depth[y0:y1, x0:x1]
        valid = colour & np.isfinite(depth_region)
        local_v, local_u = np.nonzero(valid)
        v, u = local_v + y0, local_u + x0
        profile["roi_pixel_count"] = int((y1 - y0) * (x1 - x0))
        profile["candidate_point_count"] = int(len(v))
        if not len(v):
            profile["color_depth_extraction_ms"] = (time.perf_counter() - started_stage) * 1000.0
            return finish(frame, "no_colored_depth_candidates")
        rays = frame.ray_grid()
        points = rays[v, u] * depth_region[local_v, local_u, None]
        wrist = points @ camera_rotation.T + np.array(
            [self.cfg.get("camera_depth_origin_x_m", 0.0), 0.0,
             self.cfg["camera_height_m"]]
        )
        local = wrist - np.array(self.cfg["j3_to_horn_m"])
        profile["color_depth_extraction_ms"] = (time.perf_counter() - started_stage) * 1000.0

        started_stage = time.perf_counter()
        own = cKDTree(hand).query(local)[0] < 0.003
        profile["self_point_count"] = int(np.count_nonzero(own))
        depth = frame.depth.copy()
        depth[v[own], u[own]] = np.nan
        profile["kdtree_matching_ms"] = (time.perf_counter() - started_stage) * 1000.0
        return finish(replace(frame, depth=depth))

    def fuse_frame(self, frame, degrees, register_tomatoes=True):
        """Build/update point-cloud evidence off the ROS executor thread."""
        start = time.perf_counter()
        mapped, map_profile = self.map_frame(frame, degrees)
        map_ms = (time.perf_counter() - start) * 1000.0
        start = time.perf_counter()
        # Approach frames can support the scene map. Start the tomato sweep
        # map at the stopped handover, where the target can be identified.
        if register_tomatoes:
            self.tomato_obstacles.add(mapped)
        self.evidence.add(mapped)
        add_ms = (time.perf_counter() - start) * 1000.0
        return map_ms, add_ms, map_profile

    def update_entry(self, frame, plan, selected, tracker, current_angles,
                     previous_reference, recheck_path):
        local = (np.asarray(selected) - frame.t_map_camera[:3, 3]) @ frame.t_map_camera[:3, :3]
        if local[2] <= 0.02:
            return None
        pixel = frame.intr.project(local)
        matches = []
        gate = float(self.cfg["entry_target_association_gate_m"])
        ambiguity = float(self.cfg["entry_target_association_ambiguity_m"])
        projected_pixel = (int(round(pixel[0])), int(round(pixel[1])))
        for index, detection in enumerate(frame.detections):
            if str(detection.get("class_name", "")).lower() != "tomato":
                continue
            mask = detection.get("mask")
            if mask is None:
                continue
            try:
                fruit = fit_fruit(
                    frame, detection, self.cfg,
                    self.gap_axis_camera(current_angles[0]),
                )
            except ValueError:
                continue
            world = (fruit["centre"] @ frame.t_map_camera[:3, :3].T
                     + frame.t_map_camera[:3, 3])
            distance = float(np.linalg.norm(world - np.asarray(selected)))
            if distance > gate:
                continue
            u, v = projected_pixel
            mask_support = False
            if 0 <= v < mask.shape[0] and 0 <= u < mask.shape[1]:
                mask_support = bool(mask[v, u])
            # A small 2-D mask dilation tolerates center projection and depth
            # quantization, while 3-D distance prevents a neighbouring fruit
            # with an overlapping box from taking over the locked target.
            if not mask_support and 0 <= u < mask.shape[1] and 0 <= v < mask.shape[0]:
                ys, xs = np.nonzero(mask)
                if len(xs):
                    pixel_distance = np.min((xs - u) ** 2 + (ys - v) ** 2)
                    mask_support = pixel_distance <= 8 ** 2
            score = distance + (0.0 if mask_support else 0.020)
            matches.append((score, distance, index, detection, fruit, world, mask_support))
        if not matches:
            return None
        matches.sort(key=lambda item: (item[0], item[1]))
        if (len(matches) > 1
                and matches[1][0] - matches[0][0] < ambiguity
                and matches[1][6] == matches[0][6]):
            return None
        _, _, detection_index, detection, fruit, world, _ = matches[0]
        correction = world - selected
        length = np.linalg.norm(correction)
        widen = length > self.cfg["maximum_correction_m"]
        shift_limit = self.cfg["maximum_fruit_shift_m"]
        shift_from_plan = np.linalg.norm(world - plan["centre_world"])
        replan = dict(
            replan_required=True, centre_world=world.tolist(),
            shift_mm=float(length * 1000.0),
            shift_from_plan_mm=float(shift_from_plan * 1000.0),
        )
        if max(length, shift_from_plan) > shift_limit:
            return replan
        old_diameter = float(plan["diameter_m"])
        diameter = max(old_diameter, min(
            fruit["diameter"], old_diameter + self.cfg["maximum_diameter_change_m"]
        ))
        margin = plan.get("opening_margin_m", self.cfg["opening_margin_m"])
        if widen:
            margin = self.cfg["opening_margin_m"] + self.cfg["moving_opening_extra_m"]
        fruit_for_plan = dict(fruit, diameter=diameter)
        reference = dict(
            centre_world=world.tolist(), diameter_m=fruit["diameter"],
            detection_index=detection_index, capture_stamp=frame.stamp,
        )
        if previous_reference is not None:
            # Keep exact matches accepted by the state machine even if the
            # centre has moved away from their old 3D surface.
            observed = [*previous_reference.get("observed_detections", ()),
                        (previous_reference["capture_stamp"], previous_reference["detection_index"])]
            reference["observed_detections"] = observed[-self.tomato_obstacles.cfg["max_views"]:]
        frame.metadata["tomato_sweep"] = self.tomato_obstacles.for_target(reference)
        route = None
        try:
            if recheck_path:
                frame.metadata["tomato_sweep"] = self.tomato_obstacles.for_target(reference)
                refreshed = plan_entry(
                    frame, fruit_for_plan, tracker["joints"], tracker["y_m"],
                    tracker["z_m"], self.solver, self.geometry,
                    self.robot["target"], dict(self.cfg, opening_margin_m=margin),
                    target_detection_index=detection_index, fixed_z=True,
                    fixed_yaw=plan.get("entry_yaw_rad"),
                )
                # Waypoint zero is the measured origin, already used to check
                # the sweep. Start advancing at the first new waypoint.
                route = refreshed["waypoints"][1:]
                degrees, gap = refreshed["degrees"], refreshed["gap_m"]
            else:
                degrees, gap = plan["degrees"], plan["gap_m"]
                if diameter + margin > gap + 0.0005:
                    fingers, gap = self.geometry.opening(
                        diameter, depth=plan["grasp_depth_m"], margin=margin,
                    )
                    degrees = [degrees[0], *fingers[1:]]
        except ValueError as exc:
            reason = "post-Z XY path recheck failed" if recheck_path else "entry opening update failed"
            return dict(replan, replan_reason=f"{reason}: {exc}")
        return dict(
            route=route, centre=world.tolist(),
            fruit_reference=reference, degrees=degrees,
            diameter_m=diameter, gap_m=gap,
            opening_margin_m=margin, shift_mm=float(length * 1000.0), widen=widen,
        )
