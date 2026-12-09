"""Image and path calculations executed in a process with no ROS or motor I/O."""

import math
import signal
import time
from dataclasses import replace
import cv2
import numpy as np
from scipy.spatial import cKDTree

from arm_controller_pkg.modules.ik_solver_arm3 import InverseKinematicsSolver
from arm_controller_pkg.modules.joint_path import JointPath
from arm_controller_pkg.modules.moveit_motion import MoveItCurveMotion
from vision_pkg.cutting.geometry import project
from vision_pkg.hook.cut_intrinsics import camera_model
from vision_pkg.hook.mapping import Evidence
from .geometry import (
    FingerGeometry, FruitShapeError, TomatoObstacles, collision_check, fit_fruit,
    fruit_diameter, is_stem_detection, record_sweep, red_surface_mask, rotation_y,
    stem_in_grasp, surface_detection,
)
from .planner import (
    ENTRY_IK_MAX_JOINT_STEP_RAD, plan_entry, certify_deployment, certify_waypoints,
    certify_opening_segment, certify_view_y, continuous_samples, minimum_joint_margin_deg, plan_calyx_lift, plan_retreat,
    plan_entry_staging, tool_pose,
)
from .settings import FRUIT_SELECTION_DEFAULTS
from . import front_truss


def pack_frame(frame):
    intr = frame.intr
    spec = getattr(intr, "intrinsics", None)
    camera = None if spec is None else (
        spec.width, spec.height, tuple(intr), str(spec.model), tuple(spec.coeffs)
    )
    return replace(frame, intr=tuple(intr)), camera


def pack_stem_frame(frame, cfg):
    # Historical evidence needs only masked depth, intrinsics and capture pose.
    # Keep detection indices so diagnostics still identify the recorded mask.
    detections = [
        dict(class_name=det["class_name"], mask=det["mask"]) if is_stem_detection(det) else {}
        for det in frame.detections
    ]
    return pack_frame(replace(frame, rgb=None, detections=detections,
                              metadata={"stem_red_surface": red_surface_mask(frame, cfg)}))


def depth_for_fruit_refit(depth, mask, max_sd):
    """Reject high-variance 3×3 neighborhoods, using measured depths only."""
    x, y, width, height = cv2.boundingRect(mask.astype(np.uint8))
    # Include a one-pixel halo so the fruit mask's edge uses the surrounding depth.
    roi = np.s_[max(0, y - 1):y + height + 1, max(0, x - 1):x + width + 1]
    patch = depth[roi]
    valid = np.isfinite(patch) & (patch > 0)
    samples = np.where(valid, patch, 0)
    window = (3, 3)
    opts = dict(normalize=False, borderType=cv2.BORDER_CONSTANT)
    count = cv2.boxFilter(valid.astype(np.float32), cv2.CV_64F, window, **opts)
    total = cv2.boxFilter(samples, cv2.CV_64F, window, **opts)
    squares = cv2.sqrBoxFilter(samples, cv2.CV_64F, window, **opts)
    reject = (count * squares - total ** 2) > (count * max_sd) ** 2
    filtered = depth.copy()
    np.copyto(filtered[roi], np.nan, where=reject & mask[roi])
    return filtered


_context = None


def initialize(cfg, mesh, robot, match_sender=None):
    global _context
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    cv2.setNumThreads(1)
    _context = PlanningContext(cfg, mesh, robot)
    _context.match_sender = match_sender


def execute(scene, op, packed, args, recent_stems=()):
    started = time.perf_counter()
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
        result = _context.execute(scene, op, packed, args, recent_stems)
        error = None
    except ValueError as exc:
        result, error = None, str(exc)
    if "entry_association" in diagnostics:
        diagnostics["entry_association"]["worker_ms"] = (time.perf_counter() - started) * 1000.0
    return result, error, diagnostics


class PlanningContext:
    def __init__(self, cfg, mesh, robot):
        self.cfg, self.robot = cfg, robot
        self.geometry = FingerGeometry(cfg, mesh)
        self.solver = InverseKinematicsSolver(dict(
            robot["ik_solver_params"], joint_limits_deg=robot.get(
                "joint_command_limits_deg", robot["joint_limits_deg"]
            )
        ))
        evidence_cfg = dict(fusion_window_sec=120.0, max_views=8, perception={})
        self.evidence = Evidence(evidence_cfg)
        self.tomato_obstacles = TomatoObstacles(dict(
            evidence_cfg, fusion_window_sec=cfg.get("entry_obstacle_max_age_sec", 3.0),
            ripe_surface_hsv=cfg.get("ripe_surface_hsv"), require_ripe=cfg.get("require_ripe", True),
        ))
        self.scene = None
        self.match_sender = None

    def gap_axis_camera(self, roll_deg):
        """Return the finger-gap direction in D405 optical coordinates."""
        camera_to_tool = np.asarray(
            self.robot["target"]["camera_to_end_effector"], dtype=float
        )[:3, :3]
        gap_tool = rotation_y(math.radians(float(roll_deg) - 180.0)) @ np.array(
            [1.0, 0.0, 0.0]
        )
        return camera_to_tool.T @ gap_tool

    def execute(self, scene, op, packed, args, recent_stems=()):
        if op == "retreat":
            q, y, z, return_pose, *bend = args
            result = plan_retreat(q, y, z, self.solver, self.robot, self.cfg, return_pose)
            if bend and packed is not None and scene == self.scene:
                degrees, roll_limits, fruit = bend
                frame, camera = packed
                if camera is not None:
                    frame.intr = camera_model(*camera)
                self.tomato_obstacles.add(frame)
                frame.metadata["tomato_sweep"] = self.tomato_obstacles.for_target(
                    fruit, surface_radius_m=fruit.get("sphere_radius_m"),
                )
                result["calyx_bend"] = plan_calyx_lift(
                    frame, q, y, z, degrees, roll_limits, fruit,
                    self.solver, self.geometry, self.robot, self.cfg,
                )
            return result
        if scene != self.scene:
            self.evidence.clear()
            self.tomato_obstacles.clear()
            self.scene = scene
        frame, camera = packed
        if camera is not None:
            frame.intr = camera_model(*camera)
        if op == "fusion":
            return self.fuse_frame(frame, *args)
        if op != "entry":
            if op == "grasp_clearance":
                self.tomato_obstacles.add_stem_frame(frame)
            else:
                self.tomato_obstacles.add(frame)
            for captured, camera_spec in recent_stems:
                if camera_spec is not None:
                    captured.intr = camera_model(*camera_spec)
                self.tomato_obstacles.add_stem_frame(captured)
            frame.metadata["grasp_stems"] = self.tomato_obstacles.stems(
                frame.stamp, self.cfg.get("grasp_stem_max_age_sec", 10.0),
            )
        frame.metadata["evidence"] = self.evidence
        if op == "grasp_clearance":
            q, y, z, degrees, *options = args
            reference = options[0] if options else None
            recovery = len(options) > 1 and options[1]
            pose = tool_pose(self.solver, q, y, z, self.robot["target"], self.cfg)
            if reference is not None or recovery:
                measured = self.closing_target(frame, degrees, reference)
                if measured is not None and self.geometry.can_grasp_at_pose(
                        pose, degrees, measured["centre_world"], measured["diameter_m"],
                        sphere_radius=measured["sphere_radius_m"],
                        max_forward_error_m=self.cfg.get("entry_grasp_max_forward_error_m")):
                    record_sweep(frame, path="before_closing", grasp_confirmed=True)
                    return dict(stem=None, capture_stamp=frame.stamp, fruit_reference=measured,
                                grasp_confirmed=True)
                if recovery:
                    if measured is None:
                        return dict(capture_stamp=frame.stamp, target_wait="same fruit unconfirmed before closing")
                    depth = self.geometry.grasp_coordinates(pose, degrees, measured["centre_world"])[1]
                    return dict(capture_stamp=frame.stamp, target_wait=(
                        f"fruit outside measured grasp range (depth {depth * 1000:.1f} mm)"
                    ))
            check_neighbours = bool(reference and self.cfg.get("entry_check_finger_shafts"))
            if check_neighbours:
                # Register the current neighbours even when the target is hidden by a finger.
                self.tomato_obstacles.add(frame)
                frame.metadata["tomato_sweep"] = self.tomato_obstacles.for_target(
                    reference, surface_radius_m=reference.get("sphere_radius_m"),
                )
            obstacle = stem_in_grasp(frame, self.geometry, pose, degrees, self.cfg,
                                      include_neighbours=check_neighbours,
                                      target_centre=None if reference is None else reference["centre_world"],
                                      target_radius=None if reference is None else reference.get("sphere_radius_m"))
            reason = None if obstacle is None else (
                "neighbour_in_grasp" if obstacle["obstacle"]["class_name"] == "tomato" else "stem_in_grasp"
            )
            record_sweep(frame, reason, path="before_closing", **(obstacle or {}))
            return {"stem": obstacle, "capture_stamp": frame.stamp}
        if op == "entry_staging":
            frame.metadata["tomato_sweep"] = self.tomato_obstacles.for_target()
            return plan_entry_staging(frame, *args, self.solver, self.geometry, self.robot, self.cfg)
        if op == "deploy":
            q, y, z, current, goal, fruit_reference = args
            frame.metadata["tomato_sweep"] = self.tomato_obstacles.for_target(fruit_reference)
            return certify_deployment(frame, q, y, z, self.solver, self.geometry,
                                      current, goal, self.robot["target"], self.cfg)
        if op == "orbit":
            return self.choose_view(frame, *args)
        if op == "front_assess":
            target_id, history, total = args
            return front_truss.assess_front(
                frame, target_id, history, total, self.cfg["front_truss"],
                lambda i: self.front_fruit_centre(frame, frame.detections[i]),
            )
        if op == "front_scene":
            return self.front_scene(frame, *args)
        if op == "front_return":
            return self.front_return(frame, *args)
        if op == "analyse":
            return self.analyse(frame, *args)
        if op == "entry":
            return self.update_entry(frame, *args, register_obstacles=True)
        raise ValueError("unknown grab worker operation")

    def front_fruit_centre(self, frame, detection):
        try:
            fruit = fit_fruit(frame, detection, self.cfg)
        except ValueError:
            return None
        return (fruit["centre"] @ frame.t_map_camera[:3, :3].T
                + frame.t_map_camera[:3, 3]).tolist()

    def separate_deferred_fruits(self, frame, candidates, deferred):
        if not candidates or not deferred:
            return candidates, []
        centres = np.asarray([reference["centre_world"] for _, reference in candidates])
        matched = set()
        notes = []
        for anchor in deferred:
            distances = np.linalg.norm(centres - anchor, axis=1)
            nearest = int(np.argmin(distances))
            distance = float(distances[nearest])
            if distance <= self.cfg.get("deferred_fruit_gate_m", 0.020):
                matched.add(nearest)
                notes.append(dict(anchor_m=anchor, detection_index=candidates[nearest][1]["detection_index"],
                                  distance_mm=round(distance * 1000, 2)))
        if notes and "sweep_diagnostics" in frame.metadata:
            frame.metadata["sweep_diagnostics"]["deferred_fruit_matches"] = notes
        return ([item for i, item in enumerate(candidates) if i not in matched],
                [item for i, item in enumerate(candidates) if i in matched])

    def front_scene(self, frame, control, reference, side, angle, excluded, deferred,
                    preferred_target):
        cfg = self.cfg["front_truss"]
        locked = front_truss.locked_indices(frame, control.get("target_id"))
        candidates, observed, ripe, centres = [], [], [], []
        known_side = 0
        uncertain_side = False
        gap_axis = self.gap_axis_camera((frame.metadata.get("ee_degrees") or [180.0])[0])
        red_surface = red_surface_mask(frame, self.cfg)
        skip = [*excluded, *deferred]
        expected = [
            point for point in reference["members"]
            if front_truss.world_side(point, reference, frame.intr, cfg) == side
            and not any(np.linalg.norm(np.asarray(point) - p) < self.cfg["completed_fruit_gate_m"]
                        for p in skip)
        ]
        member_gate = min(self.cfg["truss_member_gate_m"], self.cfg["entry_strict_association_gate_m"])
        camera = frame.t_map_camera
        sites = (np.asarray(reference["members"]) - camera[:3, 3]) @ camera[:3, :3]
        projected = [(frame.intr.project(p), max(frame.intr[:2]) * member_gate / p[2])
                     for p in sites if p[2] > 0.025]
        for i, det in enumerate(frame.detections):
            if str(det.get("class_name", "")).casefold() != "tomato":
                continue
            if i not in locked:
                u, v, right, bottom = det["box"]
                if not any(u - margin <= p[0] <= right + margin and v - margin <= p[1] <= bottom + margin
                           for p, margin in projected):
                    continue
            ripeness = det.get("ripeness") or {}
            is_ripe = bool(ripeness.get("ripe", ripeness.get("is_ripe", False)))
            try:
                measurement = surface_detection(det, red_surface if is_ripe else None)
                fruit = fit_fruit(frame, measurement, self.cfg, gap_axis)
            except ValueError:
                uncertain_side |= i in locked
                continue
            world = (fruit["centre"] @ frame.t_map_camera[:3, :3].T
                     + frame.t_map_camera[:3, 3])
            # A compact 3D match supports fruit that dropped out of the image
            # lock after an occlusion. Nearby ambiguous matches stay unknown.
            distances = sorted(float(np.linalg.norm(world - p)) for p in reference["members"])
            associated = bool(distances and distances[0] <= member_gate
                              and (len(distances) == 1
                                   or distances[1] - distances[0] >= self.cfg["entry_target_association_ambiguity_m"]))
            if i not in locked and not associated:
                continue
            if any(np.linalg.norm(world - p) < self.cfg["completed_fruit_gate_m"] for p in excluded):
                continue
            centres.append(world.tolist())
            observed.append(fruit)
            classified = front_truss.world_side(world, reference, frame.intr, cfg)
            if classified is None:
                uncertain_side = True
            if classified == side:
                known_side += 1
            # Pick the side to visit from the front. Once there, any registered
            # fruit with a feasible path can be harvested from that viewpoint.
            if angle is None and classified != side:
                continue
            if self.cfg.get("require_ripe", True) and not is_ripe:
                uncertain_side |= ripeness.get("is_ripe") is None
                continue
            ripe.append(fruit)
            candidates.append((fruit, dict(
                centre_world=world.tolist(), diameter_m=fruit["diameter"],
                sphere_radius_m=fruit.get("sphere_radius_m"), metric_attempt_stamp=frame.stamp,
                detection_index=i, capture_stamp=frame.stamp,
            )))
        candidates, deferred_matches = self.separate_deferred_fruits(frame, candidates, deferred)
        rejected_side = len(deferred_matches)
        centre = np.median(centres, axis=0).tolist() if centres else None
        missing = sum(not any(np.linalg.norm(np.asarray(p) - seen) <= member_gate for seen in centres)
                      for p in expected)
        visibility = dict(registered=len(centres), side_fruits=known_side, usable_ripe=len(candidates),
                          deferred_ripe=rejected_side, missing_side_fruits=missing)
        result = dict(truss_center_world=centre, truss_centres=reference["members"],
                      front_visibility=visibility)
        if preferred_target is not None:
            candidates = [c for c in candidates if np.linalg.norm(
                np.asarray(c[1]["centre_world"]) - preferred_target
            ) <= self.cfg["replan_target_gate_m"]]
            if len(candidates) != 1:
                return dict(result, reason="occluded_or_ambiguous")
        if not candidates:
            reason = (
                "occluded_or_ambiguous" if not centres or missing or uncertain_side
                else "no_entry_path" if rejected_side else "no_ripe_on_side"
            )
            return dict(result, reason=reason)
        if angle is None:
            return dict(result, reason="ready_for_view")
        choice = self.choose_fruit(
            frame, control["tracker"], candidates, observed, ripe, preferred_target, False,
            aligned_entry=True,
        )
        if "plan" not in choice:
            choice["detail"] = choice.pop("reason")
            choice["reason"] = "no_entry_path"
        return dict(result, **choice)

    def front_return(self, frame, tracker, outbound, centre, degrees):
        from arm_controller_pkg.modules.patrol_view import camera_pose

        q, y, z = tracker["joints"], tracker["y_m"], tracker["z_m"]
        target = self.robot["target"]
        return_y = outbound["y_m"]
        assisted = "y_goal_m" in outbound
        route = [dict(joints=joints, z_m=z) for joints in reversed(outbound["joints"][:-1])]
        if (abs(y - outbound.get("y_goal_m", return_y)) > (0.003 if assisted else 0.002)
                or abs(z - outbound["z_m"]) > 0.002
                or np.max(np.abs(np.asarray(q) - outbound["joints"][-1])) > 0.02):
            raise ValueError("measured pose differs from saved end of view path")
        if centre is not None:
            positions = [camera_pose(self.solver, joints, rail, z, target, camera_height=None)[:2, 3]
                         for joints, rail in ((q, y), (route[-1]["joints"], return_y))]
            offsets = np.asarray(positions) - np.asarray(centre)[:2]
            a, b = np.arctan2(offsets[:, 1], offsets[:, 0])
            if abs(self.solver.wrap(b - a)) > math.radians(45.0) + 1e-7:
                raise ValueError("measured reverse view exceeds 45 degree bound")
        frame.metadata["tomato_sweep"] = self.tomato_obstacles.for_target()
        if assisted:
            path = JointPath(q, [point["joints"] for point in route], self.solver.limits, smooth=True)
            order = self.certify_view_rail(frame, path, y, return_y, z, degrees, fallback="after",
                                           path_name="front_view_return")
            return dict(route=route, y_m=return_y, view_y_order=order)
        certify_waypoints(
            frame, continuous_samples(q, route, self.solver.limits), y, self.solver,
            self.geometry, degrees, target, self.cfg, path="front_view_return",
        )
        return dict(route=route)

    def analyse(self, frame, control, truss_centres, excluded, preferred_target=None,
                deferred=(), prefer_front=False, side_view=False, easy_probe=False,
                failed_centre=None):
        truss_centres = list(truss_centres)
        excluded = list(excluded)
        metadata = {
            k: v for k, v in frame.metadata.items()
            if k not in ("evidence", "sweep_diagnostics")
        }
        group = control.get("target_group") or {}
        # The approach box belongs to the view before the arm moved around the truss.
        box = None if side_view else group.get("box")
        candidates = []
        errors = []
        ripe_errors = []
        fallback_world = None
        shape_reobserve_world = None
        visible = unknown = ripe_available = 0
        truss_members = []
        observed_fruits = []
        ripe_fruits = []
        ee_degrees = frame.metadata.get("ee_degrees") or [180.0, 180.0, 180.0]
        gap_axis = self.gap_axis_camera(ee_degrees[0])
        red_surface = red_surface_mask(frame, self.cfg)
        for i, d in enumerate(frame.detections):
            if str(d.get("class_name", "")).lower() != "tomato":
                continue
            u, v = d["center"]
            if preferred_target is None and box and not (box[0] <= u <= box[2] and box[1] <= v <= box[3]):
                continue
            ripeness = d.get("ripeness") or {}
            ripeness_unknown = ripeness.get("is_ripe") is None
            is_ripe = bool(ripeness.get("ripe", ripeness.get("is_ripe", False)))
            if not side_view:
                visible += 1
                unknown += int(ripeness_unknown)
            try:
                measurement = surface_detection(d, red_surface if is_ripe else None)
                fruit = fit_fruit(frame, measurement, self.cfg, gap_axis)
                world = (
                    fruit["centre"] @ frame.t_map_camera[:3, :3].T
                    + frame.t_map_camera[:3, 3]
                )
                if (side_view and preferred_target is None and truss_centres
                        and min(np.linalg.norm(world - p) for p in truss_centres)
                        > self.cfg["truss_member_gate_m"]):
                    continue
                if side_view:
                    visible += 1
                    unknown += int(ripeness_unknown)
                truss_members.append(world)
                observed_fruits.append(fruit)
                if self.cfg.get("require_ripe", True) and not is_ripe:
                    continue
                if (
                    preferred_target is None and truss_centres
                    and min(np.linalg.norm(world - np.array(p)) for p in truss_centres)
                    > self.cfg["truss_member_gate_m"]
                ):
                    continue
                if not truss_centres and box is None and preferred_target is None:
                    raise ValueError("approached truss lost")
                if any(
                    np.linalg.norm(world - np.array(p))
                    < self.cfg["completed_fruit_gate_m"]
                    for p in excluded
                ):
                    continue
                if not self.cfg.get("require_ripe", True) or is_ripe:
                    ripe_available += 1
                    ripe_fruits.append(fruit)
                reference = dict(
                    centre_world=world.tolist(), diameter_m=fruit["diameter"],
                    sphere_radius_m=fruit.get("sphere_radius_m"), metric_attempt_stamp=frame.stamp,
                    detection_index=i, capture_stamp=frame.stamp,
                )
                candidates.append((fruit, reference))
                if not truss_centres:
                    truss_centres.append(world.tolist())
            except ValueError as exc:
                # A failed side-view fit does not establish that this fruit
                # belongs to the truss. Keep the visibility decision open.
                if side_view:
                    unknown += 1
                errors.append(str(exc))
                if is_ripe:
                    ripe_errors.append(str(exc))
                # This approximate near-surface anchor is only for a bounded
                # camera re-view. It is never used to plan a grasp.
                shape_failed = (
                    self.cfg.get("reobserve_on_fruit_shape_error", False)
                    and preferred_target is None and is_ripe
                    and shape_reobserve_world is None and isinstance(exc, FruitShapeError)
                )
                if (fallback_world is None or shape_failed) and d.get("mask") is not None:
                    try:
                        anchor = self.reobserve_anchor(frame, d)
                        if anchor is not None:
                            anchor_world = (
                                anchor @ frame.t_map_camera[:3, :3].T
                                + frame.t_map_camera[:3, 3]
                            )
                            if fallback_world is None:
                                fallback_world = anchor_world
                            if (shape_failed
                                    and (not truss_centres or any(
                                        np.linalg.norm(anchor_world - p) <= self.cfg["truss_member_gate_m"]
                                        for p in truss_centres
                                    ))
                                    and not any(
                                        np.linalg.norm(anchor_world - p) < self.cfg["completed_fruit_gate_m"]
                                        for p in (*excluded, *deferred)
                                    )):
                                shape_reobserve_world = anchor_world.tolist()
                    except (ValueError, IndexError):
                        pass
        candidates, deferred_matches = self.separate_deferred_fruits(frame, candidates, deferred)
        deferred_reference = deferred_matches[0][1] if deferred_matches else None
        truss_centre_world = (
            np.median(np.asarray(truss_members), axis=0).tolist()
            if truss_members else None
        )
        if preferred_target is not None:
            preferred = np.asarray(preferred_target, dtype=float)
            candidates = [
                candidate for candidate in candidates
                if np.linalg.norm(np.asarray(candidate[1]["centre_world"]) - preferred)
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
            empty_after_harvest = (
                not deferred and bool(excluded)
                and not any(str(d.get("class_name", "")).lower() == "tomato" for d in frame.detections)
                and self.truss_region_observed(frame, truss_centres + excluded)
            )
            return dict(
                reason=(
                    "no feasible untried fruit; visible ripe fruit deferred"
                    if deferred_reference is not None
                    else "no_visible_fruit_after_harvest"
                    if empty_after_harvest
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
                shape_reobserve_world=shape_reobserve_world,
                reobserve_world=(
                    deferred_reference["centre_world"] if deferred_reference is not None
                    else None if fallback_world is None else fallback_world.tolist()
                ),
            )
        if failed_centre is not None:
            candidates = [
                item for item in candidates
                if np.linalg.norm(np.asarray(item[1]["centre_world"]) - failed_centre)
                > self.cfg["replan_target_gate_m"]
            ]
            if not candidates:
                return dict(reason="no alternative fruit away from interrupted target")
        opening_check = {"check_deployment": True} if easy_probe else {}
        choice = self.choose_fruit(
            frame, control["tracker"], candidates, observed_fruits, ripe_fruits,
            preferred_target, prefer_front, aligned_entry=side_view, **opening_check,
        )
        return dict(choice, metadata=metadata, truss_centres=truss_centres,
                    shape_reobserve_world=shape_reobserve_world,
                    truss_center_world=truss_centre_world)

    def truss_region_observed(self, frame, centres):
        """Check coverage of the previously observed fruits' region."""
        if not frame.metadata.get("registered_pose"):
            return False
        transform = frame.t_map_camera
        local = (np.asarray(centres) - transform[:3, 3]) @ transform[:3, :3]
        if not np.isfinite(local).all() or np.any(local[:, 2] <= 0.06):
            return False
        height, width = frame.depth.shape
        radius = self.cfg["maximum_diameter_m"] / 2.0
        pixels = np.array([project(point, frame.intr) for point in local])
        margin = np.asarray(frame.intr[:2]) * radius / local[:, 2, None]
        left, top = (pixels - margin).min(axis=0)
        right, bottom = (pixels + margin).max(axis=0)
        if not (0 <= left < right < width and 0 <= top < bottom < height):
            return False
        depth = frame.depth[math.floor(top):math.ceil(bottom), math.floor(left):math.ceil(right)]
        return np.mean(np.isfinite(depth) & (depth > 0.06)) >= self.cfg["minimum_valid_depth_fraction"]

    def choose_fruit(self, frame, tracker, candidates, observed_fruits, ripe_fruits,
                     preferred_target, prefer_front, *, aligned_entry=False, check_deployment=False):
        selection = self.cfg.get("fruit_selection", FRUIT_SELECTION_DEFAULTS)
        required_gap = self.cfg["clearance_margin_m"] + selection["fast_clearance_m"]
        preferred_clearance = selection["preferred_clearance_m"]
        tool = tool_pose(self.solver, tracker["joints"], tracker["y_m"], tracker["z_m"],
                         self.robot["target"], self.cfg)
        degrees = frame.metadata.get("ee_degrees") or self.cfg.get("initial_ee_degrees", [180.] * 3)
        tips = [centre for centre, _ in self.geometry.tip_poses(degrees)]
        hand_centre = tool[:3, :3] @ np.mean(tips, axis=0) + tool[:3, 3]
        neighbourhood = selection["obstacle_neighbourhood_m"]
        obstacle_voxel_m = 0.008
        scores = {}
        sweeps = {}
        for fruit, reference in candidates:
            index = reference["detection_index"]
            centre = np.asarray(reference["centre_world"])
            radius = fruit.get("sphere_radius_m") or fruit["diameter"] / 2
            distance = max(0.0, float(np.linalg.norm(centre - hand_centre)) - radius)
            # Reuse registered obstacle points and the target exclusion used
            # by the planner. A spatial cell counts once across camera views.
            sweeps[index] = sweep = self.tomato_obstacles.for_target(reference)
            tree, sources, _ = sweep
            nearby = [] if tree is None else tree.query_ball_point(centre, radius + neighbourhood)
            cells = (np.floor(tree.data[nearby] / obstacle_voxel_m).astype(np.int32)
                     if nearby else np.empty((0, 3), dtype=np.int32))
            occupied = {tuple(cell) for cell in cells}
            stems = {tuple(cell) for cell, i in zip(cells, nearby)
                     if sources[i]["class_name"] in ("peduncle", "main-stem")}
            clutter_cost = selection["obstacle_voxel_cost_m"] * (len(occupied) + 4 * len(stems))
            neighbours = [other for other in observed_fruits if other is not fruit]
            # Approximate surface separation for shortlisting. The actual two-finger
            # swept clearance is evaluated by the planner for shortlisted fruits.
            gap = min((
                float(np.linalg.norm(fruit["centre"] - other["centre"]))
                - (fruit["diameter"] + other["diameter"]) / 2
                for other in neighbours
            ), default=None)
            def overlaps(other):
                ratio = fruit["centre"][2] / other["centre"][2]
                return np.linalg.norm(fruit["centre"][:2] - other["centre"][:2] * ratio) < (
                    fruit["diameter"] + other["diameter"] * ratio
                ) / 2

            blocks = sum(
                fruit["front"] < other["front"] and overlaps(other)
                for other in ripe_fruits if other is not fruit
            )
            occluders = sum(
                other["front"] + 0.005 < fruit["front"] and overlaps(other)
                for other in neighbours
            )
            scores[index] = {
                "surface_gap_m": gap, "depth_support": fruit["depth_support_fraction"],
                "overlapped_ripe_fruits": int(blocks), "foreground_fruits": int(occluders),
                "front_depth_m": fruit["front"],
                "hand_surface_distance_m": distance,
                "nearby_obstacle_voxels": len(occupied), "nearby_stem_voxels": len(stems),
                "clutter_cost_m": clutter_cost,
            }

        def shortlist_key(candidate):
            _, reference = candidate
            score = scores[reference["detection_index"]]
            gap = score["surface_gap_m"]
            gap = required_gap if gap is None else min(gap, required_gap)
            distance = score["hand_surface_distance_m"]
            return (score["foreground_fruits"], distance + score["clutter_cost_m"],
                    -gap, distance if prefer_front else -score["depth_support"])

        candidates.sort(key=shortlist_key)
        best_reference = candidates[0][1]
        observed = []
        diagnostics = frame.metadata.get("sweep_diagnostics")
        if diagnostics is not None:
            diagnostics["fruit_selection"] = dict(
                evaluated=observed, hand_centre_m=hand_centre.tolist(),
                obstacle_neighbourhood_m=neighbourhood, obstacle_voxel_m=obstacle_voxel_m,
                shortlist=[dict(detection_index=reference["detection_index"],
                                **scores[reference["detection_index"]]) for _, reference in candidates],
            )
        feasible = []
        failed = []
        for fruit, reference in candidates:
            index = reference["detection_index"]
            details = dict(
                scores[index], detection_index=index,
                centre_method=fruit.get("centre_method"), centre_pixel=fruit.get("centre_pixel"),
            )
            observed.append(details)
            frame.metadata["tomato_sweep"] = sweeps[index]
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
                    target_detection_index=index,
                    aligned_entry=aligned_entry,
                    z_config=self.robot.get("z_tracking"),
                )
                if aligned_entry or check_deployment:
                    measured_ee = frame.metadata.get("ee_degrees")
                    if measured_ee is None:
                        raise ValueError("EE pose unavailable for opening sweep")
                    certify_deployment(
                        frame, tracker["joints"], tracker["y_m"], tracker["z_m"],
                        self.solver, self.geometry, measured_ee, plan["degrees"],
                        self.robot["target"], self.cfg,
                    )
                clearance = plan["minimum_clearance_m"]
                joint_margin = plan["minimum_joint_margin_deg"]
                fast = (clearance is not None and clearance >= selection["fast_clearance_m"]
                        and joint_margin >= selection["fast_joint_margin_deg"]
                        and details["foreground_fruits"] == 0)
                measured_gap = 0.0 if clearance is None else clearance
                clearance_cost = selection["clearance_weight"] * max(0.0, preferred_clearance - measured_gap)
                # Penalize the last millimetres near contact more strongly.
                clearance_cost += 5.0 * max(0.0, selection["fast_clearance_m"] - measured_gap)
                joint_cost = 0.015 * max(0.0, selection["fast_joint_margin_deg"] - joint_margin)
                entry_cost = (plan["entry_travel_m"] + details["hand_surface_distance_m"]
                              + clearance_cost + joint_cost + details["clutter_cost_m"])
                details.update(
                    clearance_margin_m=clearance, joint_margin_deg=joint_margin,
                    travel_m=plan["entry_travel_m"], fast=fast,
                    clearance_cost_m=clearance_cost, joint_margin_cost_m=joint_cost,
                    entry_cost_m=entry_cost,
                )
                if aligned_entry:
                    details["entry_yaw_deg"] = math.degrees(plan["entry_yaw_rad"])
                feasible.append((plan, reference, details))
                isolated = (details["nearby_obstacle_voxels"] == 0
                            and (details["surface_gap_m"] is None
                                 or details["surface_gap_m"] >= 2 * required_gap))
                if len(candidates) == 1 or (
                    len(observed) == 1 and fast and isolated and clearance >= preferred_clearance
                ):
                    break
            except ValueError as exc:
                failed.append(str(exc))
                details["rejected"] = str(exc)
            # Check the remaining fruits if the shortlist has no feasible path.
            if feasible and len(observed) >= selection["maximum_comparisons"]:
                break

        if feasible:
            # All paths have passed the same collision and IK checks. Compare
            # the approach itself before counting the fruit's neighbours.
            plan, reference, details = min(
                feasible, key=lambda item: (
                    item[2]["foreground_fruits"], item[2]["entry_cost_m"],
                    -item[2]["overlapped_ripe_fruits"],
                ),
            )
            plan["fruit_selection"] = (
                "same_fruit_replan" if preferred_target is not None
                else "first_with_margin" if len(observed) == 1 and details["fast"]
                else "only_candidate" if len(candidates) == 1
                else "compared_entry_paths"
            )
            plan["evaluated_fruit_count"] = len(observed)
            plan["easy_entry"] = details["fast"]
            plan["hand_surface_distance_m"] = details["hand_surface_distance_m"]
            plan["nearby_obstacle_voxels"] = details["nearby_obstacle_voxels"]
            plan["nearby_stem_voxels"] = details["nearby_stem_voxels"]
            plan["fruit_selection_cost_m"] = details["entry_cost_m"]
            if diagnostics is not None:
                diagnostics["fruit_selection"].update(
                    selected_index=reference["detection_index"], reason=plan["fruit_selection"],
                )
            return dict(
                plan=plan, fruit_index=reference["detection_index"], fruit_reference=reference,
            )
        if diagnostics is not None:
            diagnostics["fruit_selection"].update(selected_index=None, reason="no_feasible_entry")
        return dict(
            reason=";".join(failed),
            centre_world=best_reference["centre_world"],
            fruit_reference=best_reference,
        )

    def certify_view_rail(self, frame, path, y, goal_y, z, degrees, *, fallback, **context):
        for order in ("parallel", fallback):
            try:
                certify_view_y(frame, path, y, goal_y, z, self.solver, self.geometry, degrees,
                               self.robot["target"], self.cfg, order=order, y_order=order, **context)
                return order
            except ValueError:
                if order == fallback:
                    raise

    def view_stage_candidates(self, y, *, extended=False):
        shift = self.cfg.get("view_stage_max_shift_m", 0.0)
        rails = [y]
        if shift <= 0:
            return rails, {}
        if extended:
            shift = max(shift, self.cfg.get("view_stage_ik_fallback_shift_m", 0.0))
        from y_axis_controller_pkg.backend import validate_config

        stage = validate_config(self.robot["y_stage_tracking"])
        # Keep position-controlled moves clear of the home switch and reserve
        # space at the upper end for measurement/stop tolerance.
        step = self.cfg["view_stage_step_m"]
        offsets = np.unique(np.r_[np.arange(step, shift, step), shift])
        for offset in offsets:
            for sign in (-1, 1):
                goal = float(np.clip(y + sign * offset, 0.003, stage["goal_max_m"] - 0.003))
                if all(abs(goal - used) >= 0.004 for used in rails):
                    rails.append(goal)
        return rails, stage

    def choose_view(self, frame, q, y, z, centre, front, angles, degrees, fruit_reference,
                    front_mode=False, entry_retry=False, side_reference=None):
        from arm_controller_pkg.modules.patrol_view import camera_pose, orbit
        if entry_retry and fruit_reference is not None:
            surface_radius = fruit_reference.get("sphere_radius_m")
            sweep = self.tomato_obstacles.for_target(fruit_reference, surface_radius_m=surface_radius)
        else:
            surface_radius = None
            sweep = self.tomato_obstacles.for_target(fruit_reference)
        frame.metadata["tomato_sweep"] = (
            self.tomato_obstacles.for_target() if entry_retry else sweep
        )
        target = self.robot["target"]
        current = camera_pose(self.solver, q, y, z, target, camera_height=None)
        # Front assessment sends the saved camera transform as nested lists.
        front = current if front is None else np.asarray(front, dtype=float)
        if front.shape != (4, 4) or not np.isfinite(front).all():
            raise ValueError("invalid front camera transform for side view")
        radius = surface_radius or (0.020 if fruit_reference is None else fruit_reference["diameter_m"] / 2)
        centre = np.asarray(centre, dtype=float)
        motion_cfg = self.robot.get("tracking", {})
        evaluated = []
        diagnostics = frame.metadata.get("sweep_diagnostics")
        side_sign, lateral = 0, None
        if side_reference is not None:
            side_camera = front
            pose = side_reference.get("front_pose")
            if pose is not None:
                side_camera = camera_pose(self.solver, pose["joints"], pose["y_m"], pose["z_m"],
                                          target, camera_height=None)
            lateral = float(np.subtract(side_reference["point"], side_reference["origin"]) @ side_camera[:3, 0])
            radial = front[:2, 3] - centre[:2]
            tangent = np.array([-radial[1], radial[0]])
            if abs(lateral) > self.cfg.get("view_side_deadband_m", .006) and np.linalg.norm(tangent) > 1e-6:
                side_sign = int(np.sign(lateral * (tangent @ side_camera[:2, 0])))
        if diagnostics is not None:
            diagnostics["view_selection"] = {
                "evaluated": evaluated, "fruit_lateral_offset_m": lateral,
                "preferred_angle_sign": side_sign,
            }
        best, best_score = None, None
        rails, stage = self.view_stage_candidates(y)
        extended, extended_stage = self.view_stage_candidates(y, extended=True)
        extra_rails = [pos for pos in extended if all(abs(pos - normal) >= .004 for normal in rails)]
        stage = stage or extended_stage
        stage_status = frame.metadata.get("view_stage_status", {})
        stage_speed = self.cfg.get("view_stage_speed_m_s", 0.04)
        clearance_margin = self.cfg.get("clearance_margin_m", 0.001)
        # View scores still need a bin width when no obstacle margin is requested.
        clearance_bin = clearance_margin or 0.001
        fast_gap = clearance_margin + self.cfg.get("fruit_selection", FRUIT_SELECTION_DEFAULTS)["fast_clearance_m"]
        for angle in angles:
            details = {"angle_deg": angle}
            evaluated.append(details)
            trials = []
            angle_best, angle_score = None, None
            if stage:
                offsets = np.array([front[:2, 3], current[:2, 3]]) - centre[:2]
                a, b = np.arctan2(offsets[:, 1], offsets[:, 0])
                if abs(self.solver.wrap(a + math.radians(angle) - b)) > math.radians(45) + 1e-9:
                    details["rejected"] = "measured view exceeds 45 degree bounded sweep"
                    continue
            for index, goal_y in enumerate([*rails, *extra_rails]):
                if index == len(rails):
                    ik_failed = any(any(word in trial.get("rejected", "") for word in
                                        ("joint_limit", "IK branch", "joint limit", "ik_unreachable"))
                                    for trial in trials)
                    if angle_best is not None or not ik_failed:
                        break
                    details["extended_rail_search"] = True
                rail_travel = abs(goal_y - y)
                wait = 0.0
                rail_sec = 0.0
                if rail_travel:
                    reversal = stage_status.get("y_last_direction", 0) * (goal_y - y) < 0
                    wait = float(stage_status.get("y_reversal_remaining_sec", 0.0)) if reversal else 0.0
                    rail_sec = rail_travel / stage_speed + stage["settle_sec"] + 0.2 + wait
                trial = dict(y_m=goal_y, y_travel_m=rail_travel, y_reversal_wait_sec=wait)
                trials.append(trial)
                try:
                    joints = orbit(self.solver, q, goal_y, z, target, centre, front, angle, dict(
                        minimum_view_distance_m=0.07, maximum_view_distance_m=0.5,
                        maximum_view_displacement_m=0.2,
                        use_calibrated_depth_origin=front_mode or entry_retry or bool(stage),
                        view_start_y_m=y,
                    ))
                    if not joints:
                        raise ValueError("empty reobservation path")
                    route = [dict(joints=point, z_m=z) for point in joints]
                    view = camera_pose(self.solver, joints[-1], goal_y, z, target, camera_height=None)
                    travel = float(np.linalg.norm(view[:3, 3] - current[:3, 3]))
                    if rail_travel and travel > 0.2:
                        raise ValueError("measured view displacement exceeds configured bound")
                    joint_margin = minimum_joint_margin_deg(joints, self.solver.limits)
                    if (entry_retry or rail_travel) and joint_margin < 1.0:
                        raise ValueError("side view too close to a joint limit")
                    path = JointPath(q, joints, self.solver.limits, smooth=True)
                    motion = MoveItCurveMotion(
                        path, motion_cfg.get("max_joint_velocity_rad_s", 0.25),
                        motion_cfg.get("max_joint_acceleration_rad_s2", 0.8), 120.0, 0.01,
                    )
                    arm_sec = float(motion.ends[-1])
                    if rail_travel and angle_best is not None and (
                            max(arm_sec, rail_sec) >= angle_best[0]["motion_sec"]):
                        trial["skipped"] = "same camera goal has a faster certified path"
                        continue
                    order = None
                    if rail_travel:
                        order = self.certify_view_rail(
                            frame, path, y, goal_y, z, degrees, fallback="before",
                            view_angle_deg=float(angle), stage_y_m=goal_y,
                        )
                    else:
                        certify_waypoints(
                            frame, continuous_samples(q, route, self.solver.limits),
                            y, self.solver, self.geometry, degrees, target, self.cfg,
                            view_angle_deg=float(angle),
                        )
                    seconds = arm_sec + rail_sec if order == "before" else max(arm_sec, rail_sec)
                    side_gap, centre_gap = self.view_openings(sweep[0], view, centre, radius)
                    if entry_retry and seconds >= 10.0:
                        raise ValueError("side view exceeds 10s estimate")
                except ValueError as exc:
                    trial["rejected"] = str(exc)
                    continue
                trial.update(side_gap_m=side_gap, centre_gap_m=centre_gap,
                             joint_margin_deg=joint_margin, travel_m=travel,
                             motion_sec=seconds, arm_motion_sec=arm_sec,
                             y_motion_sec=rail_sec, y_order=order)
                if entry_retry:
                    gap = min(side_gap, centre_gap, max(clearance_bin, radius / 2))
                    preference = (round(gap / clearance_bin), -seconds)
                elif front_mode:
                    preference = (round(side_gap / clearance_bin),
                                  round(centre_gap / clearance_bin), -seconds)
                else:
                    # A clear centre alone doesn't help when the sides are
                    # occluded. Compare the tightest gap, then take the quicker
                    # view and check the real entry after moving.
                    gap = min(side_gap, centre_gap, fast_gap)
                    preference = (round(gap / clearance_bin), -seconds,
                                  round(side_gap / clearance_bin), round(centre_gap / clearance_bin))
                score = (bool(side_sign and angle * side_sign > 0.0),
                         *preference, -rail_travel, joint_margin)
                if angle_score is None or score > angle_score:
                    angle_score = score
                    angle_best = (trial, dict(route=route, front=front, angle_deg=angle,
                                              joint_margin_deg=joint_margin, motion_sec=seconds))
                    if order is not None:
                        angle_best[1].update(y_m=goal_y, view_y_order=order)
            if len(trials) > 1:
                details["stage_trials"] = trials
            if angle_best is None:
                details["rejected"] = trials[0]["rejected"]
            else:
                trial, candidate = angle_best
                details.update(trial)
                if best_score is None or angle_score > best_score:
                    best, best_score = candidate, angle_score
        if best is None:
            reason = "; ".join(
                f"{item['angle_deg']:+g}deg: {item['rejected']}" for item in evaluated
            ) or "no unused side angle"
            if entry_retry:
                return {"reason": reason}
            raise ValueError(reason)
        if diagnostics is not None:
            diagnostics["view_selection"]["selected_angle_deg"] = best["angle_deg"]
        return best

    @staticmethod
    def view_openings(tree, camera, centre, radius):
        """Estimate visibility of the centre and both sides from registered points."""
        if tree is None:
            return 0.0, 0.0
        axis = centre - camera[:3, 3]
        distance = float(np.linalg.norm(axis))
        if distance < 1e-6:
            return 0.0, 0.0
        axis /= distance
        # The candidate camera's horizontal axis lies in the XY plane and
        # points across the view toward the two sides of the fruit.
        across = np.cross(axis, [0.0, 0.0, 1.0])
        norm = float(np.linalg.norm(across))
        if norm < 1e-6:
            return 0.0, 0.0
        across /= norm
        rays = tree.data - camera[:3, 3]
        depths = rays @ axis
        foreground = (depths > 0.02) & (depths <= distance)
        if not foreground.any():
            return radius, radius
        projected = rays[foreground] * (distance / depths[foreground])[:, None]
        offsets = np.array([-radius, 0.0, radius])
        sightlines = centre - camera[:3, 3] + offsets[:, None] * across
        distances = [
            min(radius, float(np.min(np.linalg.norm(projected - sightline, axis=1))))
            for sightline in sightlines
        ]
        return min(distances[0], distances[2]), distances[1]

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
        # Project the fingertip box corners to bound the image region.
        # Matched robot pixels become unknown rays in the evidence map.
        started_stage = time.perf_counter()
        camera_rotation = np.array(self.robot["target"]["camera_to_end_effector"])[
            :3, :3
        ]
        tip_poses = tuple(self.geometry.tip_poses(degrees))
        hand = self.geometry.corners(tip_poses)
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
        height, width = frame.depth.shape
        box_visible = visible.reshape(2, -1)
        if np.any(box_visible.any(axis=1) & ~box_visible.all(axis=1)):
            # A box clipped by the camera plane can cover pixels beyond the
            # projection of its visible corners.
            x0, y0, x1, y1 = 0, 0, width, height
        else:
            uv = np.array([frame.intr.project(point) for point in camera_points[visible]])
            uv = uv[np.isfinite(uv).all(axis=1)]
            if not len(uv):
                profile["image_projection_ms"] = (time.perf_counter() - started_stage) * 1000.0
                return finish(frame, "projection_invalid")
            margin = 64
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
        tip_match_m = 0.003
        # Any point within the matching margin of a box must be within
        # this optical-Z interval before RGB-D backprojection.
        low_z = camera_points[:, 2].min() - tip_match_m
        high_z = camera_points[:, 2].max() + tip_match_m
        valid = colour & (depth_region >= low_z) & (depth_region <= high_z)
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
        own = self.geometry.near_tips(local, tip_poses, tip_match_m)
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

    def entry_surface_support(self, frame, local, radius, rows, cols):
        depth = frame.depth[rows, cols]
        valid = np.isfinite(depth) & (depth > 0.06) & (depth < 0.6)
        rays = frame.ray_grid()[rows[valid], cols[valid]]
        ray_sq = np.einsum("ij,ij->i", rays, rays)
        along = rays @ local
        disc = along**2 - ray_sq * (local @ local - radius**2)
        intersects = disc > 0
        expected = (along[intersects] - np.sqrt(disc[intersects])) / ray_sq[intersects]
        error = depth[valid][intersects] - expected
        gate_m = self.cfg["entry_surface_gate_m"]
        return dict(valid_points=int(valid.sum()), gate_mm=gate_m * 1000.0,
                    matching_points=int(np.count_nonzero((expected > 0.06) & (abs(error) <= gate_m))))

    def match_partial_entry_surface(self, frame, plan, radius, diagnostics, red_surface):
        """Use a visible patch of the saved fruit, with its original centre and opening."""
        centre = np.asarray(plan["centre_world"])
        local = (centre - frame.t_map_camera[:3, 3]) @ frame.t_map_camera[:3, :3]
        if local[2] <= 0.06:
            return None
        pixel = frame.intr.project(local)
        if not np.isfinite(pixel).all():
            return None
        u, v = (int(round(value)) for value in pixel)
        window = int(np.clip(0.7 * max(frame.intr[:2]) * radius / local[2], 12, 48))
        h, w = frame.depth.shape
        x0, x1 = max(0, u - window), min(w, u + window + 1)
        y0, y1 = max(0, v - window), min(h, v + window + 1)
        if x0 >= x1 or y0 >= y1:
            return None
        candidates = []
        diagnostics["partial_surface"] = evidence = []
        for index, detection in enumerate(frame.detections):
            mask = surface_detection(detection, red_surface).get("mask")
            if str(detection.get("class_name", "")).casefold() != "tomato" or mask is None:
                continue
            rows, cols = np.nonzero(mask[y0:y1, x0:x1])
            rows, cols = rows[::2] + y0, cols[::2] + x0
            inside = (rows - v)**2 + (cols - u)**2 <= window**2
            if np.count_nonzero(inside) < 24:
                continue
            support = self.entry_surface_support(frame, local, radius, rows[inside], cols[inside])
            evidence.append(dict(index=index, **support))
            if support["matching_points"] >= max(24, 0.45 * support["valid_points"]):
                candidates.append(index)
        if len(candidates) != 1:
            return None
        index = candidates[0]
        diagnostics.update(reason="matched", method="partial_surface", selected_index=index)
        return index, dict(centre=local, diameter=plan["diameter_m"], sphere_radius_m=radius,
                           local_surface_only=True, partial_surface=True,
                           metric_attempt_stamp=frame.stamp), centre

    def match_unmasked_entry_surface(self, frame, reference, diagnostics=None):
        """Verify the red surface of the locked fruit without a new YOLO mask."""
        if reference is None or reference.get("sphere_radius_m") is None:
            return None
        if diagnostics and any("distance_mm" in candidate for candidate in diagnostics["candidates"]):
            return None
        age = frame.stamp - reference.get("metric_attempt_stamp", reference["capture_stamp"])
        if not 0 <= age <= self.cfg["entry_reobserve_timeout_sec"] + self.cfg["maximum_observation_age_sec"]:
            return None
        red = red_surface_mask(frame, self.cfg)
        if red is None:
            return None
        centre = np.asarray(reference["centre_world"])
        local = (centre - frame.t_map_camera[:3, 3]) @ frame.t_map_camera[:3, :3]
        radius = reference["sphere_radius_m"]
        if local[2] - radius <= 0.06:
            return None
        pixel = frame.intr.project(local)
        if not np.isfinite(pixel).all():
            return None
        u, v = np.rint(pixel).astype(int)
        h, w = frame.depth.shape
        if not (0 <= u < w and 0 <= v < h):
            return None
        window = int(np.clip(0.65 * min(frame.intr[:2]) * radius / local[2], 12, 48))
        x0, x1 = max(0, u - window), min(w, u + window + 1)
        y0, y1 = max(0, v - window), min(h, v + window + 1)
        rows, cols = np.mgrid[y0:y1:2, x0:x1:2]
        inside = (rows - v)**2 + (cols - u)**2 <= window**2
        rows, cols = rows[inside], cols[inside]
        # A competing tomato mask may explain part of the red patch.
        available = red[rows, cols].copy()
        for det in frame.detections:
            mask = det.get("mask")
            if (mask is not None and str(det.get("class_name", "")).casefold() == "tomato"
                    and (reference.get("track_id") is None
                         or det.get("fruit_id") != reference["track_id"])):
                available &= ~mask[rows, cols]
        support = self.entry_surface_support(frame, local, radius, rows[available], cols[available])
        if support["matching_points"] < max(48, 0.60 * support["valid_points"], 0.20 * len(rows)):
            return None
        return support

    def match_entry_fruit(self, frame, selected, current_angles, plan, previous_reference,
                          recheck_path):
        started = time.perf_counter()
        previous_centre = np.asarray(selected, dtype=float)
        strict = self.cfg.get("entry_require_mask_and_3d", False)
        gate_key = ("entry_strict_association_gate_m" if strict
                    else "entry_target_association_gate_m")
        gate = float(self.cfg[gate_key])
        diagnostics = dict(
            strict=strict, capture_stamp=frame.stamp, frame_id=frame.frame_id,
            reference_centre_m=previous_centre.tolist(), projected_pixel=None,
            gate_mm=gate * 1000.0, candidates=[], selected_index=None,
            fit_count=0, fit_ms=0.0,
        )
        if "sweep_diagnostics" in frame.metadata:
            frame.metadata["sweep_diagnostics"]["entry_association"] = diagnostics
        red_surface = red_surface_mask(frame, self.cfg)
        local = (previous_centre - frame.t_map_camera[:3, 3]) @ frame.t_map_camera[:3, :3]
        if local[2] <= 0.02:
            diagnostics["reason"] = "reference_outside_depth_range"
            return None
        pixel = frame.intr.project(local)
        if not np.isfinite(pixel).all():
            diagnostics["reason"] = "invalid_projection"
            return None
        matches = []
        ambiguity = float(self.cfg["entry_target_association_ambiguity_m"])
        u, v = int(round(pixel[0])), int(round(pixel[1]))
        diagnostics["projected_pixel"] = [u, v]
        # Only the small area around the projected centre can support a match.
        radius = 8
        projected_masks = []
        for index, detection in enumerate(frame.detections):
            if str(detection.get("class_name", "")).lower() != "tomato":
                continue
            mask = detection.get("mask")
            if mask is None:
                diagnostics["candidates"].append(dict(index=index, reason="no_mask"))
                continue
            rows, cols = (), ()
            if 0 <= v < mask.shape[0] and 0 <= u < mask.shape[1]:
                x0, y0 = max(0, u - radius), max(0, v - radius)
                ys, xs = np.nonzero(mask[y0:v + radius + 1, x0:u + radius + 1])
                inside = (xs + x0 - u) ** 2 + (ys + y0 - v) ** 2 <= radius ** 2
                rows, cols = ys[inside] + y0, xs[inside] + x0
            if strict and not len(rows):
                diagnostics["candidates"].append(
                    dict(index=index, mask_support=False, reason="outside_reference_mask",
                         fitted=False)
                )
                continue
            projected_masks.append((index, rows, cols))

        surface_match = None
        ref = previous_reference or {}
        sphere_radius = ref.get("sphere_radius_m")
        drift = previous_centre - np.asarray(plan["centre_world"])
        # A provisional centre shift must be confirmed by more metric fits.
        # The local depth check can only corroborate a centre on the current path.
        if (strict and len(projected_masks) == 1 and sphere_radius is not None
                and np.linalg.norm(drift[:2]) < self.cfg["entry_replan_shift_m"]
                and abs(drift[2]) <= self.cfg["entry_replan_z_tolerance_m"]):
            index, rows, cols = projected_masks[0]
            # Intersect the calibrated rays with the last fitted fruit sphere.
            # Use the camera-facing surface; background and occluders do not
            # count as evidence, even when their pixels belong to the mask.
            if red_surface is not None:
                red = red_surface[rows, cols]
                rows, cols = rows[red], cols[red]
            support = self.entry_surface_support(frame, local, sphere_radius, rows, cols)
            diagnostics["local_surface"] = support
            if support["matching_points"] >= max(24, 0.40 * len(rows), 0.65 * support["valid_points"]):
                last_attempt = ref.get("metric_attempt_stamp", ref["capture_stamp"])
                retained_geometry = dict(
                    centre=local, diameter=plan["diameter_m"], sphere_radius_m=sphere_radius,
                    local_surface_only=True, metric_attempt_stamp=last_attempt,
                )
                surface_match = (index, retained_geometry, previous_centre)
                if (not recheck_path
                        and 0.0 <= frame.stamp - last_attempt < self.cfg["entry_geometry_refresh_sec"]):
                    diagnostics.update(reason="matched", method="local_surface",
                                       selected_index=index,
                                       association_ms=(time.perf_counter() - started) * 1000.0)
                    return surface_match

        gap_axis = self.gap_axis_camera(current_angles[0])
        for index, rows, _ in projected_masks:
            mask_support = bool(len(rows))
            fit_started = time.perf_counter()
            diagnostics["fit_count"] += 1
            try:
                measurement = surface_detection(frame.detections[index], red_surface)
                fruit = fit_fruit(frame, measurement, self.cfg, gap_axis,
                                  include_surface=True)
            except ValueError as exc:
                diagnostics["candidates"].append(
                    dict(index=index, mask_support=mask_support, reason=str(exc), fitted=True)
                )
                continue
            finally:
                diagnostics["fit_ms"] += (time.perf_counter() - fit_started) * 1000.0
            world = (fruit["centre"] @ frame.t_map_camera[:3, :3].T
                     + frame.t_map_camera[:3, 3])
            distance = float(np.linalg.norm(world - previous_centre))
            within_3d = distance <= gate
            diagnostics["candidates"].append(dict(
                index=index, centre_m=world.tolist(), distance_mm=distance * 1000.0,
                centre_method=fruit.get("centre_method"), centre_pixel=fruit.get("centre_pixel"),
                mask_support=mask_support, within_3d=within_3d, fitted=True,
            ))
            if not within_3d:
                continue
            score = distance + (0.0 if mask_support else 0.020)
            matches.append((score, distance, index, fruit, world, mask_support))
        diagnostics["association_ms"] = (time.perf_counter() - started) * 1000.0
        if not matches:
            metric_conflict = any("distance_mm" in candidate for candidate in diagnostics["candidates"])
            if surface_match is not None and not metric_conflict:
                index, fruit, _ = surface_match
                fruit["metric_attempt_stamp"] = frame.stamp
                diagnostics.update(reason="matched", method="local_surface_after_fit_rejection",
                                   selected_index=index)
                return surface_match
            if (strict and not metric_conflict and sphere_radius is not None
                    and self.cfg.get("entry_partial_surface_enabled", False)):
                partial = self.match_partial_entry_surface(frame, plan, sphere_radius, diagnostics,
                                                           red_surface)
                diagnostics["association_ms"] = (time.perf_counter() - started) * 1000.0
                if partial is not None:
                    return partial
            diagnostics["reason"] = "no_mask_and_3d_match" if strict else "no_3d_match"
            return None
        matches.sort(key=lambda item: (item[0], item[1]))
        if (len(matches) > 1
                and matches[1][0] - matches[0][0] < ambiguity
                and matches[1][-1] == matches[0][-1]):
            diagnostics["reason"] = "ambiguous_candidates"
            return None
        _, _, detection_index, fruit, world, _ = matches[0]
        diagnostics.update(reason="matched", method="metric_fit", selected_index=detection_index)
        return detection_index, fruit, world

    def recheck_entry_candidate(self, frame, cached, result, tracker, current_angles,
                                width, margin, diagnostics, previous_y):
        """Reuse stopped-pose IK only after a new match and both fresh sweeps."""
        q, y, z = tracker["joints"], tracker["y_m"], tracker["z_m"]
        # Identical joint angles on today's measured rail/height translate
        # the whole approved trajectory and its aim by this amount.
        translation = np.array([0.0, y - previous_y, z - cached["route"][0]["z_m"]])
        centre = np.asarray(cached.get("route_centre", cached["centre"])) + translation
        drift = np.asarray(result["centre"]) - centre
        if (np.linalg.norm(drift[:2]) >= self.cfg["entry_replan_shift_m"]
                or abs(drift[2]) > self.cfg["entry_replan_z_tolerance_m"]
                or width + margin > cached["gap_m"] + 0.0005):
            return False
        route = []
        for waypoint in cached["route"]:
            point = dict(waypoint, z_m=z)
            if "tool" in point:
                tool = np.array(point["tool"], dtype=float)
                tool[:3, 3] += translation
                point["tool"] = tool.tolist()
            route.append(point)
        angles = cached["degrees"]
        target = self.robot["target"]
        try:
            certify_opening_segment(frame, q, q, y, z, self.solver, self.geometry,
                                    current_angles, angles, target, self.cfg)
            samples = continuous_samples(q, route, self.solver.limits)
            certify_waypoints(frame, samples, y, self.solver, self.geometry,
                              angles, target, self.cfg, path="stopped_xy_revalidation",
                              allow_tip_contact=True)
            check_neighbours = self.cfg.get("entry_check_finger_shafts", False)
            if check_neighbours or frame.metadata.get("grasp_stems"):
                for point in route[-1:]:
                    pose = tool_pose(self.solver, point["joints"], y, z, target, self.cfg)
                    obstacle = stem_in_grasp(frame, self.geometry, pose, angles, self.cfg,
                                              include_neighbours=check_neighbours, target_centre=result["centre"],
                                              target_radius=result["fruit_reference"].get("sphere_radius_m"))
                    if obstacle:
                        reason = ("neighbour_in_grasp" if obstacle["obstacle"]["class_name"] == "tomato"
                                  else "stem_in_grasp")
                        record_sweep(frame, reason, path="stopped_xy_revalidation", **obstacle)
                        return False
        except ValueError:
            return False
        result.update(path_status="updated", route=route, route_centre=centre.tolist(),
                      degrees=angles, gap_m=cached["gap_m"], diameter_m=max(width, cached["diameter_m"]),
                      minimum_clearance_m=cached.get("minimum_clearance_m"))
        diagnostics.update(path_status="updated", reused_ik=True)
        return True

    def closing_target(self, frame, angles, previous_reference):
        """Refresh the target's detection index before testing closing clearance."""
        if previous_reference is None:
            return None
        centre = previous_reference["centre_world"]
        match = self.match_entry_fruit(frame, centre, angles, previous_reference,
                                       previous_reference, True)
        if match is None:
            diagnostics = frame.metadata.get("sweep_diagnostics", {}).get("entry_association")
            if (previous_reference.get("unmasked_surface")
                    and self.match_unmasked_entry_surface(frame, previous_reference, diagnostics)):
                return dict(previous_reference, capture_stamp=frame.stamp, detection_index=None)
            return None
        index, fruit, world = match
        track_id = frame.detections[index].get("fruit_id")
        expected_id = previous_reference.get("track_id")
        if expected_id is not None and track_id != expected_id:
            return None
        observed = dict(previous_reference.get("observed_detections", ()))
        observed[previous_reference["capture_stamp"]] = previous_reference["detection_index"]
        return dict(previous_reference, centre_world=world.tolist(), diameter_m=fruit["diameter"],
                    sphere_radius_m=fruit.get("sphere_radius_m"), track_id=track_id,
                    detection_index=index, capture_stamp=frame.stamp,
                    observed_detections=list(observed.items()))

    def stopped_entry_grasp(self, frame, tracker, angles, reference, *, lifted):
        """Find a grasp at the stopped pose or one reachable by a short Z correction."""
        q, y, z = tracker["stopped_joints"], tracker["y_m"], tracker["z_m"]
        target = self.robot["target"]
        pose = tool_pose(self.solver, q, y, z, target, self.cfg)
        centre = reference["centre_world"]
        shape = dict(sphere_radius=reference["sphere_radius_m"],
                     max_forward_error_m=self.cfg.get("entry_grasp_max_forward_error_m"))
        if self.geometry.can_grasp_at_pose(pose, angles, centre, reference["diameter_m"], **shape):
            return dict(lift_m=0.0)
        if lifted:
            return None
        lift = min(
            self.cfg["entry_grasp_z_correction_max_m"],
            self.robot["z_tracking"]["max_position_m"] - z,
            centre[2] - pose[2, 3] + self.cfg["grasp_z_offset_m"],
        )
        if lift < 0.003:
            return None
        pose[2, 3] += lift
        if not self.geometry.can_grasp_at_pose(pose, angles, centre, reference["diameter_m"], **shape):
            return None
        frame.metadata["tomato_sweep"] = self.tomato_obstacles.for_target(reference)
        height_samples = np.linspace(z, z + lift, math.ceil(lift / 0.001) + 1)[1:]
        try:
            certify_waypoints(frame, [dict(joints=q, z_m=h) for h in height_samples],
                              y, self.solver, self.geometry, angles, target, self.cfg,
                              path="stopped_entry_z_correction")
        except ValueError:
            return None
        return dict(lift_m=float(lift))

    def refit_entry_fruit(self, frame, plan, selected, reference, roll, sd, retry):
        """Re-estimate the already matched fruit without modifying the obstacle map."""
        detection = frame.detections[reference["detection_index"]]
        measurement = surface_detection(detection, red_surface_mask(frame, self.cfg))
        mask = measurement.get("mask")
        if mask is None or not mask.any():
            raise ValueError("no usable mask for depth-filtered refit")
        filtered = replace(frame, depth=depth_for_fruit_refit(frame.depth, mask, sd))
        fruit = fit_fruit(filtered, measurement, self.cfg, self.gap_axis_camera(roll))
        centre = frame.t_map_camera[:3, :3] @ fruit["centre"] + frame.t_map_camera[:3, 3]
        delta = centre - np.asarray(plan["centre_world"])
        shift = float(np.linalg.norm(delta[:2]))
        retry.update(filtered_xy_shift_mm=shift * 1000.0, filtered_z_shift_mm=float(delta[2] * 1000.0))
        gate_key = ("entry_strict_association_gate_m" if self.cfg.get("entry_require_mask_and_3d")
                    else "entry_target_association_gate_m")
        if (np.linalg.norm(centre - selected) > self.cfg[gate_key]
                or np.linalg.norm(centre - reference["centre_world"]) > self.cfg["replan_target_gate_m"]):
            raise ValueError("filtered centre outside the locked fruit gate")
        if shift * 1000.0 >= retry["raw_xy_shift_mm"]:
            raise ValueError("filtered centre did not reduce the XY shift")
        if abs(delta[2]) > self.cfg["entry_replan_z_tolerance_m"]:
            raise ValueError("filtered centre outside the staged height tolerance")
        return fruit, centre, shift

    def update_entry(self, frame, plan, selected, tracker, current_angles,
                     previous_reference, recheck_path, entry_segment=None, *, register_obstacles=False):
        match = self.match_entry_fruit(
            frame, selected, current_angles, plan, previous_reference, recheck_path,
        )
        diagnostics = frame.metadata.get("sweep_diagnostics", {}).get("entry_association", {})
        unmasked = (match is None and entry_segment and entry_segment.get("allow_unmasked")
                    and self.cfg.get("entry_unmasked_surface_enabled")
                    and self.match_unmasked_entry_surface(frame, previous_reference, diagnostics))
        if unmasked:
            ref = previous_reference
            world = np.asarray(ref["centre_world"])
            local = (world - frame.t_map_camera[:3, 3]) @ frame.t_map_camera[:3, :3]
            match = None, dict(centre=local, diameter=ref["diameter_m"], sphere_radius_m=ref["sphere_radius_m"],
                               metric_attempt_stamp=ref.get("metric_attempt_stamp", ref["capture_stamp"]),
                               partial_surface=True), world
            diagnostics.update(reason="matched", method="unmasked_red_depth", unmasked_support=unmasked)
        sender = getattr(self, "match_sender", None)
        if match is not None and sender is not None:
            sender.send(("match", self.scene, tracker["token"], frame.stamp, match[2].tolist()))
        if register_obstacles:
            self.tomato_obstacles.add(frame)
            frame.metadata["grasp_stems"] = self.tomato_obstacles.stems(
                frame.stamp, self.cfg.get("grasp_stem_max_age_sec", 10.0),
            )
        if match is None:
            return None
        detection_index, fruit, world = match
        previous_centre = np.asarray(selected, dtype=float)
        local_only = fruit.get("local_surface_only", False)
        old_diameter = float(plan["diameter_m"])
        diameter = max(old_diameter, min(
            fruit["diameter"], old_diameter + self.cfg["maximum_diameter_change_m"]
        ))
        margin = self.cfg["opening_margin_m"]
        reference = dict(
            centre_world=world.tolist(), diameter_m=fruit["diameter"],
            sphere_radius_m=fruit.get("sphere_radius_m"),
            partial_surface=fruit.get("partial_surface", False),
            metric_attempt_stamp=fruit.get("metric_attempt_stamp", frame.stamp),
            track_id=(previous_reference.get("track_id") if unmasked
                      else frame.detections[detection_index].get("fruit_id")),
            detection_index=detection_index, capture_stamp=frame.stamp,
        )
        if unmasked:
            reference["unmasked_surface"] = True
        if previous_reference is not None:
            # A viewpoint can stay in the map for more than eight association
            # updates. Keep its known target exclusion until the view expires.
            observed = dict(previous_reference.get("observed_detections", ()))
            observed[previous_reference["capture_stamp"]] = previous_reference["detection_index"]
            reference["observed_detections"] = [
                (stamp, observed[stamp])
                for stamp, _, _ in self.tomato_obstacles.views if stamp in observed
            ]
        delta = world - np.asarray(plan["centre_world"])
        shift = float(np.linalg.norm(delta[:2]))
        result = dict(
            route=None, centre=world.tolist(), fruit_reference=reference,
            degrees=list(plan["degrees"]), diameter_m=diameter, gap_m=plan["gap_m"],
            opening_margin_m=margin,
            measured_diameter_mm=None if local_only else float(fruit["diameter"] * 1000),
            xy_shift_mm=shift * 1000, path_status="unchanged", opening_error=None,
        )
        diagnostics["z_shift_mm"] = float(delta[2] * 1000)
        stopped_grasp = entry_segment.get("stopped_grasp") if entry_segment else None
        if stopped_grasp:
            # Use a fresh metric fit for a decision to close or move Z.
            if not local_only:
                pose = tool_pose(self.solver, tracker["stopped_joints"], tracker["y_m"],
                                 tracker["z_m"], self.robot["target"], self.cfg)
                coordinates = self.geometry.grasp_coordinates(pose, current_angles, world)
                diagnostics.update(
                    stopped_grasp_depth_mm=float(coordinates[1] * 1000),
                    stopped_grasp_lateral_mm=float(coordinates[0] * 1000),
                    stopped_grasp_height_mm=float(coordinates[2] * 1000),
                )
            grasp = None if local_only else self.stopped_entry_grasp(
                frame, tracker, current_angles, reference, lifted=stopped_grasp == "after_lift",
            )
            if grasp is not None:
                status = "grasp_at_stop" if grasp["lift_m"] == 0 else "grasp_z_correction"
                diagnostics.update(path_status=status, **grasp)
                return dict(result, path_status=status, stopped_grasp=grasp)
            if stopped_grasp == "after_lift":
                status = "grasp_geometry_unconfirmed_after_z_correction"
                diagnostics["path_status"] = status
                return dict(result, path_status=status, path_error=status)
        if unmasked and not recheck_path:
            return dict(result, path_status="unmasked_surface_requires_stopped_recheck")
        shift_threshold = float(self.cfg["entry_replan_shift_m"])
        refresh_xy = False
        moving_sweep_clear = False
        if entry_segment is not None and not recheck_path:
            if abs(delta[2]) > self.cfg["entry_replan_z_tolerance_m"]:
                result["path_status"] = "fruit_height_changed"
            elif shift >= shift_threshold:
                confirmed = (previous_reference is not None
                             and 0 < frame.stamp - previous_reference["capture_stamp"]
                             <= self.cfg["maximum_observation_age_sec"]
                             and np.linalg.norm(
                                 previous_centre[:2] - np.asarray(plan["centre_world"])[:2]
                             ) >= shift_threshold
                             and np.linalg.norm(world[:2] - previous_centre[:2])
                             <= shift_threshold)
                if confirmed:
                    refresh_xy = True
                else:
                    result["path_status"] = "fruit_shift_unconfirmed"
        if recheck_path and entry_segment and entry_segment.get("resume"):
            if abs(delta[2]) > self.cfg["entry_replan_z_tolerance_m"]:
                result["path_status"] = "fruit_height_changed"
                diagnostics["path_status"] = result["path_status"]
                return result
        needs_wider_opening = not local_only and diameter + margin > result["gap_m"] + 0.0005
        opening_in_progress = entry_segment is not None and entry_segment["opening_in_progress"]
        next_waypoint = None if entry_segment is None else entry_segment["next_waypoint"]
        if (recheck_path or refresh_xy or needs_wider_opening
                or opening_in_progress or (entry_segment and entry_segment.get("current_samples") is not None)
                or next_waypoint is not None):
            frame.metadata["tomato_sweep"] = self.tomato_obstacles.for_target(reference)
        target = self.robot["target"]
        if (not recheck_path and entry_segment
                and result["path_status"] in ("unchanged", "fruit_shift_unconfirmed")
                and (entry_segment.get("current_samples") is not None
                                        or next_waypoint is not None)):
            try:
                # Validate the moving segment even when it is the last one.
                for samples in (entry_segment.get("current_samples"), entry_segment.get("next_samples")):
                    if samples is not None:
                        certify_opening_segment(
                            frame, None, None, tracker["y_m"], tracker["z_m"],
                            self.solver, self.geometry, plan["degrees"], plan["degrees"],
                            target, self.cfg, joint_samples=samples,
                        )
                if next_waypoint is not None and entry_segment.get("next_samples") is None:
                    certify_opening_segment(frame, tracker["joints"], next_waypoint["joints"],
                                            tracker["y_m"], tracker["z_m"], self.solver, self.geometry,
                                            plan["degrees"], plan["degrees"], target, self.cfg)
                check_neighbours = self.cfg.get("entry_check_finger_shafts", False)
                if check_neighbours or frame.metadata.get("grasp_stems"):
                    for point in entry_segment.get("grasp_endpoints", ()):
                        pose = tool_pose(self.solver, point["joints"], tracker["y_m"],
                                         tracker["z_m"], target, self.cfg)
                        obstacle = stem_in_grasp(frame, self.geometry, pose, plan["degrees"], self.cfg,
                                                  include_neighbours=check_neighbours, target_centre=world,
                                                  target_radius=reference.get("sphere_radius_m"))
                        if obstacle:
                            reason = ("neighbour_in_grasp" if obstacle["obstacle"]["class_name"] == "tomato"
                                      else "stem_in_grasp")
                            record_sweep(frame, reason, path="moving_entry", **obstacle)
                            raise ValueError(reason)
                moving_sweep_clear = True
                if sender is not None and not opening_in_progress and not refresh_xy:
                    sender.send(("clear", self.scene, tracker["token"], frame.stamp, world.tolist()))
            except ValueError:
                refresh_xy = True
        if sender is not None and not recheck_path and (
                refresh_xy or result["path_status"] == "fruit_height_changed"):
            sender.send(("invalidated", self.scene, tracker["token"], frame.stamp, world.tolist()))
        refreshed = None
        try:
            if recheck_path or refresh_xy:
                route_cfg = dict(self.cfg, opening_margin_m=margin)
                current_roll = float(plan["degrees"][0])
                resume = bool(entry_segment and entry_segment.get("resume"))
                route_cfg["roll_candidates_deg"] = [current_roll]
                plan_args = (
                    frame, dict(fruit, diameter=diameter), tracker["joints"],
                    tracker["y_m"], tracker["z_m"], self.solver, self.geometry, target,
                )
                plan_options = dict(
                    target_detection_index=detection_index, fixed_z=True,
                    fixed_yaw=plan.get("entry_yaw_rad"), allow_correction=refresh_xy or resume,
                    continuous=recheck_path,
                    aligned_entry=plan.get("aligned_entry", False),
                )
                cached = entry_segment.get("candidate") if entry_segment and recheck_path else None
                if (cached and cached["degrees"][0] == current_roll
                        and self.recheck_entry_candidate(frame, cached, result, tracker, current_angles,
                                                         diameter, margin, diagnostics,
                                                         entry_segment["candidate_stage_y_m"])):
                    return result
                try:
                    refreshed = plan_entry(*plan_args, route_cfg, **plan_options,
                                           roll_change_from=current_angles if recheck_path else None)
                except ValueError:
                    if local_only or unmasked:
                        raise
                    if cached and cached["degrees"][0] != current_roll:
                        try:
                            measured, _ = fruit_diameter(fruit["surface_points"], self.cfg,
                                                         self.gap_axis_camera(cached["degrees"][0]))
                        except ValueError:
                            pass  # Other feasible rolls can have a valid diameter.
                        else:
                            if self.recheck_entry_candidate(
                                    frame, cached, result, tracker, current_angles,
                                    max(old_diameter, measured), margin, diagnostics,
                                    entry_segment["candidate_stage_y_m"]):
                                return result
                    alternatives = [
                        roll for roll in self.cfg["roll_candidates_deg"]
                        if abs(roll - current_roll) > 0.1
                    ]
                    if not alternatives:
                        raise
                    route_cfg["roll_candidates_deg"] = alternatives

                    def diameter_for_roll(roll):
                        measured, _ = fruit_diameter(
                            fruit["surface_points"], self.cfg, self.gap_axis_camera(roll),
                        )
                        return max(old_diameter, min(
                            measured, old_diameter + self.cfg["maximum_diameter_change_m"],
                        ))

                    refreshed = plan_entry(
                        *plan_args, route_cfg, **plan_options,
                        roll_change_from=current_angles, diameter_for_roll=diameter_for_roll,
                    )
                    result["roll_change_from"] = list(current_angles)
                if unmasked:
                    # Only a short final adjustment may use the saved RGB-D surface.
                    poses = np.array([point["tool"] for point in refreshed["waypoints"]])
                    if np.max(np.linalg.norm(poses[:, :2, 3] - poses[0, :2, 3], axis=1)) > (
                            2 * self.cfg["waypoint_step_m"]):
                        raise ValueError("unmasked surface: final adjustment exceeds two entry steps")
        except ValueError as exc:
            refreshed = None
            filter_sd = self.cfg.get("entry_replan_depth_filter_sd_m", 0.0)
            if (filter_sd > 0.0 and shift >= shift_threshold and not local_only and not unmasked
                    and not fruit.get("partial_surface")):
                started = time.perf_counter()
                retry = dict(sd_mm=filter_sd * 1000.0, raw_xy_shift_mm=shift * 1000.0,
                             raw_path_error=str(exc), accepted=False)
                diagnostics["depth_filter_retry"] = retry
                try:
                    estimate, centre, new_shift = self.refit_entry_fruit(
                        frame, plan, previous_centre, reference, current_angles[0], filter_sd, retry,
                    )
                    # Keep at least the opening requested by the raw measurement.
                    width = max(diameter, min(estimate["diameter"],
                                               old_diameter + self.cfg["maximum_diameter_change_m"]))
                    refreshed = plan_entry(
                        frame, dict(estimate, diameter=width), tracker["joints"], tracker["y_m"],
                        tracker["z_m"], self.solver, self.geometry, target,
                        dict(route_cfg, roll_candidates_deg=[current_roll]), **plan_options,
                        roll_change_from=current_angles if recheck_path else None,
                    )
                except ValueError as filtered_error:
                    retry["reason"] = str(filtered_error)
                else:
                    retry["accepted"] = True
                    diameter = width
                    reference.update(centre_world=centre.tolist(), diameter_m=estimate["diameter"],
                                     sphere_radius_m=estimate["sphere_radius_m"])
                    result.update(centre=reference["centre_world"], xy_shift_mm=new_shift * 1000.0,
                                  measured_diameter_mm=estimate["diameter"] * 1000.0)
                    diagnostics["z_shift_mm"] = retry["filtered_z_shift_mm"]
                    # Let the normal stopped-pose path check accept the replacement.
                    moving_sweep_clear = False
                finally:
                    retry["elapsed_ms"] = (time.perf_counter() - started) * 1000.0
            if refreshed is None:
                result.update(path_status="no_replanned_path", path_error=str(exc))
                if recheck_path:
                    diagnostics["path_status"] = result["path_status"]
                    return result
        if refreshed is not None:
            result.update(
                route=refreshed["waypoints"][1:], path_status="updated",
                degrees=refreshed["degrees"], gap_m=refreshed["gap_m"],
                diameter_m=refreshed["diameter_m"],
                minimum_clearance_m=refreshed.get("minimum_clearance_m"),
            )

        roll_changed = abs(result["degrees"][0] - plan["degrees"][0]) > 0.1
        if not recheck_path and not roll_changed:
            try:
                if needs_wider_opening:
                    fingers, gap = self.geometry.opening(
                        diameter, depth=plan["grasp_depth_m"], margin=margin,
                    )
                    result.update(degrees=[plan["degrees"][0], *fingers[1:]], gap_m=gap)
                if (entry_segment is not None
                        and (opening_in_progress or result["gap_m"] > plan["gap_m"] + 0.0005)):
                    segments = [(entry_segment["measured_joints"], tracker["joints"],
                                 entry_segment.get("current_samples"))]
                    if (not result["route"] and entry_segment.get("remaining_samples")
                            and result["gap_m"] > plan["gap_m"] + 0.0005):
                        # A live width update can outlast the current XY
                        # segment. Validate it along the whole approved suffix.
                        segments = [(None, None, entry_segment["remaining_samples"])]
                    following = (result["route"][0] if result["route"]
                                 else entry_segment["next_waypoint"])
                    if following is not None and segments[0][0] is not None:
                        segments.append((tracker["joints"], following["joints"],
                                         entry_segment.get("next_samples") if not result["route"] else None))
                    for first, last, samples in segments:
                        certify_opening_segment(
                            frame, first, last, tracker["y_m"], tracker["z_m"],
                            self.solver, self.geometry, current_angles, result["degrees"],
                            target, self.cfg, joint_samples=samples,
                        )
            except ValueError as exc:
                result["opening_error"] = str(exc)
        result["grasp_after_pause"] = bool(moving_sweep_clear and not local_only and not roll_changed
                                           and result["path_status"] == "updated"
                                           and result["opening_error"] is None)
        diagnostics.update(path_status=result["path_status"], xy_shift_mm=result["xy_shift_mm"],
                           measured_diameter_mm=result["measured_diameter_mm"],
                           requested_gap_mm=result["gap_m"] * 1000,
                           requested_roll_deg=result["degrees"][0],
                           grasp_after_pause=result["grasp_after_pause"],
                           opening_error=result["opening_error"])
        return result
