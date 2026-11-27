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
from .geometry import FingerGeometry, TomatoObstacles, fit_fruit, collision_check
from .planner import (
    plan_entry, certify_deployment, certify_waypoints, plan_retreat, tool_pose,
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
                front = camera_pose(self.solver, q, y, z, target)
            joints = orbit(self.solver, q, y, z, target, centre, front, angle, dict(
                camera_height_above_j3_m=self.cfg["camera_height_m"],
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

    def analyse(self, frame, control, truss_centres, excluded, preferred_target=None):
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
        fallback_world = None
        visible = unknown = ripe = 0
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
            if self.cfg.get("require_ripe",True) and not ripeness.get("ripe", ripeness.get("is_ripe", False)):
                continue
            ripe += 1
            try:
                fruit = fit_fruit(frame, d, self.cfg)
                world = (
                    fruit["centre"] @ frame.t_map_camera[:3, :3].T
                    + frame.t_map_camera[:3, 3]
                )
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
                reference = dict(
                    centre_world=world.tolist(), diameter_m=fruit["diameter"],
                    detection_index=i, capture_stamp=frame.stamp,
                )
                candidates.append((fruit["front"], fruit, reference))
                if not truss_centres:
                    truss_centres.append(world.tolist())
            except ValueError as exc:
                errors.append(str(exc))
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
                )
        if not candidates:
            return dict(
                reason=(
                    "ripeness_or_visibility_unknown"
                    if unknown or not visible
                    else "no_confirmed_ripe_fruit" if not errors else ";".join(errors)
                ),
                metadata=metadata,
                truss_centres=truss_centres,
                reobserve_world=(
                    None if fallback_world is None else fallback_world.tolist()
                ),
            )
        candidates.sort(key=lambda v: v[0])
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
                return dict(
                    plan=plan,
                    fruit_index=reference["detection_index"],
                    fruit_reference=reference,
                    metadata=metadata,
                    truss_centres=truss_centres,
                )
            except ValueError as exc:
                failed.append(str(exc))
        return dict(
            reason=";".join(failed),
            centre_world=best_reference["centre_world"],
            fruit_reference=best_reference,
            metadata=metadata,
            truss_centres=truss_centres,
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
        if degrees is None:
            return frame
        # Remove only measured robot-colour pixels close to the calibrated
        # current CAD. Their rays become unknown, never free behind the hand.
        # Project the current EE CAD into the image and inspect only its
        # calibrated footprint. A full-frame Python deprojection loop was the
        # dominant latency in the Orin timing capture (1.4-1.6s per frame).
        camera_rotation = np.array(self.robot["target"]["camera_to_end_effector"])[
            :3, :3
        ]
        hand = self.geometry.points(degrees)
        camera_points = (
            hand + np.array(self.cfg["j3_to_horn_m"])
            - np.array([0.0, 0.0, self.cfg["camera_height_m"]])
        ) @ camera_rotation
        visible = (camera_points[:, 2] > 0.02) & np.isfinite(camera_points).all(axis=1)
        if not visible.any():
            return frame
        uv = np.array([frame.intr.project(point) for point in camera_points[visible]])
        uv = uv[np.isfinite(uv).all(axis=1)]
        if not len(uv):
            return frame
        margin = 64
        height, width = frame.depth.shape
        x0 = max(0, int(np.floor(uv[:, 0].min())) - margin)
        x1 = min(width, int(np.ceil(uv[:, 0].max())) + margin + 1)
        y0 = max(0, int(np.floor(uv[:, 1].min())) - margin)
        y1 = min(height, int(np.ceil(uv[:, 1].max())) + margin + 1)
        if x0 >= x1 or y0 >= y1:
            return frame

        hsv = cv2.cvtColor(frame.rgb[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
        colour = (
            (hsv[:, :, 0] >= 80) & (hsv[:, :, 0] <= 125) & (hsv[:, :, 1] > 75)
        ) | ((hsv[:, :, 1] < 55) & (hsv[:, :, 2] > 120))
        depth_region = frame.depth[y0:y1, x0:x1]
        valid = colour & np.isfinite(depth_region)
        local_v, local_u = np.nonzero(valid)
        v, u = local_v + y0, local_u + x0
        if not len(v):
            return frame
        rays = frame.ray_grid()
        points = rays[v, u] * depth_region[local_v, local_u, None]
        wrist = points @ camera_rotation.T + np.array(
            [0.0, 0.0, self.cfg["camera_height_m"]]
        )
        local = wrist - np.array(self.cfg["j3_to_horn_m"])
        own = cKDTree(hand).query(local)[0] < 0.003
        depth = frame.depth.copy()
        depth[v[own], u[own]] = np.nan
        return replace(frame, depth=depth)

    def fuse_frame(self, frame, degrees, register_tomatoes=True):
        """Build/update point-cloud evidence off the ROS executor thread."""
        start = time.perf_counter()
        mapped = self.map_frame(frame, degrees)
        map_ms = (time.perf_counter() - start) * 1000.0
        start = time.perf_counter()
        # Approach frames can support the scene map. Start the tomato sweep
        # map at the stopped handover, where the target can be identified.
        if register_tomatoes:
            self.tomato_obstacles.add(mapped)
        self.evidence.add(mapped)
        add_ms = (time.perf_counter() - start) * 1000.0
        return map_ms, add_ms

    def update_entry(self, frame, route, plan, selected, tracker, current_angles, previous_reference):
        local = (np.asarray(selected) - frame.t_map_camera[:3, 3]) @ frame.t_map_camera[:3, :3]
        if local[2] <= 0.02:
            return None
        pixel = frame.intr.project(local)
        matches = []
        for index, detection in enumerate(frame.detections):
            if str(detection.get("class_name", "")).lower() != "tomato":
                continue
            x0, y0, x1, y1 = detection["box"]
            if x0 - 12 <= pixel[0] <= x1 + 12 and y0 - 12 <= pixel[1] <= y1 + 12:
                matches.append((index, detection))
        if len(matches) != 1:
            return None
        detection_index, detection = matches[0]
        try:
            fruit = fit_fruit(frame, detection, self.cfg)
        except ValueError:
            return None
        world = fruit["centre"] @ frame.t_map_camera[:3, :3].T + frame.t_map_camera[:3, 3]
        correction = world - selected
        length = np.linalg.norm(correction)
        widen = length > self.cfg["maximum_correction_m"]
        shift_limit = self.cfg["maximum_fruit_shift_m"]
        shift_from_plan = np.linalg.norm(world - plan["centre_world"])
        if max(length, shift_from_plan) > shift_limit:
            return dict(
                replan_required=True,
                centre_world=world.tolist(),
                shift_mm=float(length * 1000.0),
                shift_from_plan_mm=float(shift_from_plan * 1000.0),
            )
        old_diameter = plan["diameter_m"]
        diameter = max(old_diameter, min(
            fruit["diameter"], old_diameter + self.cfg["maximum_diameter_change_m"]
        ))
        degrees = plan["degrees"]
        gap = plan["gap_m"]
        margin = plan.get("opening_margin_m", self.cfg["opening_margin_m"])
        if widen:
            margin = self.cfg["opening_margin_m"] + self.cfg["moving_opening_extra_m"]
        if diameter - old_diameter < 0.0005:
            diameter = old_diameter
        if diameter + margin > gap:
            degrees, gap = self.geometry.opening(
                diameter, depth=plan["grasp_depth_m"], margin=margin
            )
            degrees[0] = plan["degrees"][0]
        if length <= 0.0005:
            correction[:] = 0
        seed = np.asarray(tracker["joints"])
        z = tracker["z_m"]
        y = tracker["y_m"]
        if widen and not route:
            # At the last waypoint, align with the moved centre before closing.
            route = [dict(joints=seed.tolist(), z_m=z)]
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
        if degrees != plan["degrees"]:
            certify_deployment(
                frame, seed, tracker["y_m"], tracker["z_m"], self.solver, self.geometry,
                current_angles, degrees, self.robot["target"], self.cfg,
            )
        if degrees != plan["degrees"] or np.any(correction):
            target = self.robot["target"]
            z_config = self.robot["z_tracking"]
            for i, waypoint in enumerate(route):
                pose = self.solver.forward_kinematics(waypoint["joints"])
                solution = self.solver.solve_tracking(
                    [pose[0] + correction[0], pose[1] + correction[1], pose[2]], seed
                )
                if not solution.success or max(abs(solution.joints - seed)) > 0.15:
                    raise ValueError("updated fruit pose unreachable")
                next_z = waypoint["z_m"] + float(correction[2])
                if not z_config["min_position_m"] <= next_z <= z_config["max_position_m"]:
                    raise ValueError("updated fruit height outside Z limits")

                # The arm tracker moves Z first and then the planar joints.
                z_steps = max(1, math.ceil(abs(next_z - z) / self.cfg["waypoint_step_m"]))
                joint_steps = max(1, math.ceil(max(abs(solution.joints - seed)) / 0.02))
                samples = [(seed, h) for h in np.linspace(z, next_z, z_steps + 1)[1:]]
                samples.extend(
                    (q, next_z) for q in np.linspace(seed, solution.joints, joint_steps + 1)[1:]
                )
                for sample_index, (q, h) in enumerate(samples):
                    tool = tool_pose(self.solver, q, y, h, target, self.cfg)
                    clear, reason, _ = collision_check(
                        frame, self.geometry, tool, degrees, self.cfg,
                        path="updated_entry", waypoint_index=i, sample_index=sample_index,
                        target_detection_index=detection_index,
                    )
                    if not clear:
                        raise ValueError("updated entry " + reason)
                waypoint["joints"] = solution.joints.tolist()
                waypoint["z_m"] = next_z
                waypoint["tool"] = tool.tolist()
                seed = solution.joints
                z = next_z
        return dict(
            route=route, centre=(np.asarray(selected) + correction).tolist(),
            fruit_reference=reference, degrees=degrees, diameter_m=diameter, gap_m=gap,
            opening_margin_m=margin, shift_mm=float(length * 1000.0), widen=widen,
        )
