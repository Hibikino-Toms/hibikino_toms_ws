"""Joint-feasible planar entry poses with fixed Y stage and metric Z."""

import math
import json
import numpy as np
from arm_controller_pkg.modules.joint_path import JointPath
from .geometry import collision_check, grasp_roll_target, record_sweep, rotation_y, stem_in_grasp

ENTRY_IK_MAX_JOINT_STEP_RAD = 0.25


def minimum_joint_margin_deg(joints, limits):
    angles = np.asarray(joints, dtype=float)
    lower, upper = np.asarray(limits, dtype=float).T
    return math.degrees(float(np.min(np.minimum(angles - lower, upper - angles))))


def tool_rotation(yaw, reference):
    a = yaw - math.radians(reference)
    return np.array(
        [[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]
    )


def plan_entry(frame, fruit, q, y, z, solver, geometry, target, cfg, *,
               target_detection_index=None, fixed_z=False, fixed_yaw=None,
               allow_correction=False, roll_change_from=None, diameter_for_roll=None,
               continuous=False, aligned_entry=False, z_config=None):
    centre = fruit["centre"] @ frame.t_map_camera[:3, :3].T + frame.t_map_camera[:3, 3]
    grasp_z_offset = cfg.get("grasp_z_offset_m", 0.0)
    grasp_lateral_offset = cfg.get("grasp_lateral_offset_m", 0.0)
    horn = np.asarray(cfg["j3_to_horn_m"])
    # Roll leaves the forward grip offset unchanged, and yaw preserves Z.
    # A fruit outside the Z stroke cannot be recovered by changing these angles.
    height = float(z if fixed_z else centre[2] + grasp_z_offset - horn[2])
    if not fixed_z and z_config is not None:
        z_min, z_max = z_config["min_position_m"], z_config["max_position_m"]
        if not z_min <= height <= z_max:
            raise ValueError(f"entry_Z_outside_bounds: {height*1000:.1f}mm outside "
                             f"{z_min*1000:.1f}–{z_max*1000:.1f}mm")
    opening, gap = geometry.opening(fruit["diameter"])
    # Interpolate in tracking_base, where the registered fruit already lies.
    # The planar solver uses the moving arm base, so subtract Y only at IK.
    origin = solver.forward_kinematics(q) + np.array([0.0, y, 0.0])
    initial_j3 = origin[:2] - solver.lengths[3] * np.array(
        [math.cos(origin[2]), math.sin(origin[2])]
    )
    rejected = []
    best_plan = None
    best_score = None
    ik_limit_events = []
    ik_limit_counts = [0, 0, 0]
    limits_deg = np.degrees(solver.limits)

    def record_ik_limit(solution, yaw_offset, roll, travel, step, steps, u, goal):
        q_deg = np.degrees(solution.joints)
        hits = []
        # IK returns its bounded iterate. A failed solve at a joint limit must
        # record the actual q vector and identify which bound(s) it reached.
        for axis, (value, (low, high)) in enumerate(zip(q_deg, limits_deg), 1):
            if value <= low + 0.05:
                side, bound = "lower", low
            elif value >= high - 0.05:
                side, bound = "upper", high
            elif value < low:
                side, bound = "below", low
            elif value > high:
                side, bound = "above", high
            else:
                continue
            ik_limit_counts[axis - 1] += 1
            hits.append(dict(joint=f"q{axis}", angle_deg=round(float(value), 3),
                             side=side, limit_deg=round(float(bound), 3)))
        event = dict(
            reason=solution.reason,
            q_deg=[round(float(v), 3) for v in q_deg],
            limits_deg=[[round(float(a), 3), round(float(b), 3)] for a, b in limits_deg],
            hit=hits,
            yaw_offset_deg=float(yaw_offset),
            roll_deg=float(roll),
            travel_mm=round(float(travel) * 1000.0, 2),
            waypoint=f"{step}/{steps}",
            progress=round(float(u), 4),
            goal_xy_m=[round(float(v), 5) for v in goal[:2]],
            goal_xy_frame="arm_base",
            goal_yaw_deg=round(math.degrees(float(goal[2])), 3),
            position_error_mm=round(float(solution.position_error_m) * 1000.0, 2),
            yaw_error_deg=round(math.degrees(float(solution.angle_error_rad)), 3),
        )
        # Preserve a bounded number of representative events; per-axis counts
        # below still include every rejected IK candidate.
        if len(ik_limit_events) < 12:
            ik_limit_events.append(event)

    if fixed_yaw is None:
        yaw_candidates = [
            (float(offset), origin[2] + math.radians(float(offset)))
            for offset in cfg["yaw_offsets_deg"]
        ]
    else:
        fixed_yaw = float(fixed_yaw)
        yaw_offset = math.degrees(solver.wrap(fixed_yaw - origin[2]))
        yaw_candidates = [(yaw_offset, fixed_yaw)]

    rolls = cfg["roll_candidates_deg"]
    if roll_change_from is not None:
        rolls = sorted(rolls, key=lambda angle: abs(angle - roll_change_from[0]))
    for yaw_offset, yaw in yaw_candidates:
        rotation = tool_rotation(yaw, target["camera_reference_yaw_deg"])
        forward = rotation[:, 1]
        aim = centre + rotation @ [grasp_lateral_offset, 0.0, grasp_z_offset]
        for roll in rolls:
            # Rotation travel is the first score component for a replacement.
            # A more distant roll cannot beat a certified nearer one.
            if (roll_change_from is not None and best_score is not None
                    and -abs(roll - roll_change_from[0]) < best_score[0]):
                break
            diameter = fruit["diameter"]
            roll_opening, roll_gap = opening, gap
            if diameter_for_roll is not None:
                try:
                    diameter = diameter_for_roll(roll)
                    roll_opening, roll_gap = geometry.opening(diameter)
                except ValueError as exc:
                    rejected.append(str(exc))
                    continue
            degrees = [roll, *roll_opening[1:]]
            if roll_change_from is not None:
                try:
                    certify_opening_segment(
                        frame, q, q, y, z, solver, geometry, roll_change_from,
                        degrees, target, cfg,
                    )
                except ValueError as exc:
                    rejected.append(str(exc))
                    continue
            grip = rotation_y(math.radians(roll - 180)) @ np.array(
                [0.0, geometry.depth, 0.0]
            )
            j3 = aim - rotation @ (horn + grip)
            # FK includes Link4 after J3; preserve the calibrated endpoint model.
            end = j3[:2] + solver.lengths[3] * np.array([math.cos(yaw), math.sin(yaw)])
            travel = float((j3[:2] - initial_j3) @ forward[:2])
            distance = float(np.linalg.norm(end - origin[:2]))
            forward_ok = travel > 0 or (
                allow_correction and travel >= -cfg["waypoint_step_m"]
            )
            if not forward_ok or travel > cfg["maximum_entry_m"] or distance <= 1e-9:
                rejected.append("entry_distance_outside_bounds")
                continue
            step_m = cfg["waypoint_step_m"]
            final_alignment = aligned_entry and travel > 0
            if aligned_entry and not final_alignment and not (
                    allow_correction and fixed_yaw is not None and distance <= 2 * step_m
                    and abs(solver.wrap(yaw - origin[2])) <= math.radians(1.0)):
                rejected.append("aligned_entry_no_forward_distance")
                continue
            if final_alignment:
                # Align at a pose behind the grasp goal, then advance with fixed yaw.
                straight_length = min(travel, cfg["front_truss"]["straight_length_m"])
                start = end - straight_length * forward[:2]
                yaw_change = solver.wrap(yaw - origin[2])
                staging_steps = max(
                    math.ceil(np.linalg.norm(start - origin[:2]) / step_m),
                    math.ceil(abs(yaw_change) / math.radians(4.0)),
                )
                if np.linalg.norm(start - origin[:2]) < 0.0002 and abs(yaw_change) < 0.001:
                    staging_steps = 0
                straight_steps = max(1, math.ceil(straight_length / step_m))
                goals = [(origin[:2], origin[2])]
                for i in range(1, staging_steps + 1):
                    u = i / staging_steps
                    goals.append((origin[:2] + u * (start - origin[:2]), origin[2] + u * yaw_change))
                for i in range(1, straight_steps + 1):
                    goals.append((start + (i / straight_steps) * (end - start), yaw))
            else:
                steps = max(1, math.ceil(distance / step_m))
                goals = [(origin[:2] + (i / steps) * (end - origin[:2]), yaw)
                         for i in range(steps + 1)]
            steps = len(goals) - 1
            seed = np.array(q)
            waypoints = []
            reason = None
            clearance = None
            for i, (xy, angle) in enumerate(goals):
                u = i / steps
                ik_goal = [xy[0], xy[1] - y, angle]
                solution = solver.solve_tracking(ik_goal, seed)
                if not solution.success:
                    reason = "IK_" + solution.reason
                    if solution.reason in ("joint_limit", "current_joint_limit"):
                        record_ik_limit(
                            solution, yaw_offset, roll, travel, i, steps,
                            u, ik_goal,
                        )
                    break
                if max(abs(solution.joints - seed)) > ENTRY_IK_MAX_JOINT_STEP_RAD:
                    reason = "IK_branch_jump"
                    break
                seed = np.array(solution.joints)
                tool = tool_pose(solver, seed, y, height, target, cfg)
                clear, why, margin = collision_check(
                    frame, geometry, tool, degrees, cfg,
                    allow_tip_contact=True,
                    path="entry", waypoint_index=i, waypoint_count=steps + 1,
                    yaw_offset_deg=float(yaw_offset),
                    target_detection_index=target_detection_index,
                )
                if not clear:
                    reason = why
                    break
                if i == steps:
                    obstruction = stem_in_grasp(frame, geometry, tool, degrees, cfg,
                                                include_neighbours=cfg.get("entry_check_finger_shafts", False),
                                                target_centre=centre, target_radius=fruit.get("sphere_radius_m"))
                    if obstruction:
                        reason = ("neighbour_in_grasp" if obstruction["obstacle"]["class_name"] == "tomato"
                                  else "stem_in_grasp")
                        record_sweep(frame, reason, path="entry_grasp_zone", waypoint_index=i,
                                     target_detection_index=target_detection_index,
                                     servo_deg=degrees, **obstruction)
                        break
                if margin is not None and (clearance is None or margin < clearance):
                    clearance = margin
                waypoints.append(
                    dict(joints=seed.tolist(), z_m=height, tool=tool.tolist())
                )
            if reason:
                rejected.append(reason)
                continue
            if continuous or aligned_entry:
                try:
                    samples = continuous_samples(q, waypoints[1:], solver.limits)
                    certify_waypoints(
                        frame, samples,
                        y, solver, geometry, degrees, target, cfg, path="continuous_entry",
                        allow_tip_contact=True,
                        target_detection_index=target_detection_index,
                    )
                    if final_alignment:
                        lateral = np.array([-forward[1], forward[0]])
                        for sample in samples:
                            if sample["segment_index"] < staging_steps:
                                continue
                            pose = solver.forward_kinematics(sample["joints"])
                            delta = pose[:2] + [0.0, y] - start
                            if (abs(float(delta @ lateral)) > 0.002
                                    or abs(solver.wrap(pose[2] - yaw)) > math.radians(1.0)):
                                raise ValueError("aligned_entry_curve_deviation")
                except ValueError as exc:
                    rejected.append(str(exc))
                    continue
            joint_margin = minimum_joint_margin_deg(
                [point["joints"] for point in waypoints], solver.limits,
            )
            candidate = dict(
                waypoints=waypoints,
                degrees=degrees,
                gap_m=roll_gap,
                opening_margin_m=cfg["opening_margin_m"],
                centre_world=centre.tolist(),
                diameter_m=diameter,
                minimum_clearance_m=clearance,
                minimum_joint_margin_deg=joint_margin,
                entry_travel_m=sum(float(np.linalg.norm(b[0] - a[0]))
                                   for a, b in zip(goals, goals[1:])) + abs(height - z),
                grasp_depth_m=geometry.depth,
                grasp_z_offset_m=grasp_z_offset,
                grasp_lateral_offset_m=grasp_lateral_offset,
                entry_yaw_rad=float(yaw),
                aligned_entry=aligned_entry,
                rejected=rejected,
            )
            # Among feasible paths, prefer the largest fingertip clearance;
            # ties favour the red-equator centre and the least angular change.
            # The target remains centred on the fitted fruit (zero Z offset).
            score = (
                0.0 if roll_change_from is None else -abs(float(roll) - roll_change_from[0]),
                -1.0 if clearance is None else float(clearance),
                joint_margin,
                -abs(float(grasp_z_offset)),
                -abs(float(yaw_offset)),
                -abs(float(roll) - 180.0),
            )
            if best_score is None or score > best_score:
                best_plan, best_score = candidate, score
    if best_plan is not None:
        best_plan["rejected"] = rejected
        return best_plan
    summary = "no entry candidate: " + ",".join(sorted(set(rejected)))
    if ik_limit_events:
        summary += " IK_LIMIT_DIAG=" + json.dumps(
            dict(count_by_joint=dict(zip(("q1", "q2", "q3"), ik_limit_counts)),
                 events=ik_limit_events),
            separators=(",", ":"),
        )
    raise ValueError(summary)


def tool_pose(solver, joints, y, z, target, cfg):
    x, local_y, yaw = solver.forward_kinematics(joints)
    tool = np.eye(4)
    tool[:3, :3] = tool_rotation(yaw, target["camera_reference_yaw_deg"])
    tool[:3, 3] = [x - solver.lengths[3]*math.cos(yaw),
                   local_y + y - solver.lengths[3]*math.sin(yaw), z]
    tool[:3, 3] += tool[:3, :3] @ np.asarray(cfg["j3_to_horn_m"])
    return tool


def certify_waypoints(frame, waypoints, y, solver, geometry, degrees, target, cfg, **context):
    for i, waypoint in enumerate(waypoints):
        tool = tool_pose(solver, waypoint["joints"], waypoint.get("y_m", y),
                         waypoint["z_m"], target, cfg)
        clear, reason, _ = collision_check(
            frame, geometry, tool, degrees, cfg,
            waypoint_index=i, waypoint_count=len(waypoints), **context,
        )
        if not clear:
            raise ValueError("motion sweep " + reason)
    return True


def continuous_samples(start, waypoints, limits):
    """Sample the same joint curves the tracker will execute at fixed Z."""
    path = JointPath(start, [point["joints"] for point in waypoints], limits, smooth=True)
    return [
        dict(joints=joints, z_m=point["z_m"], segment_index=i)
        for i, point in enumerate(waypoints)
        for joints in path.segment_samples(i)[1:]
    ]


def certify_view_y(frame, path, start_y, goal_y, z, solver, geometry, degrees, target, cfg,
                   *, order, **context):
    """Check both fingertip sweeps, allowing arbitrary relative arm/Y timing."""
    tree, sources, _ = frame.metadata["tomato_sweep"]
    if tree is None:
        return
    fingers = geometry.points(degrees).reshape(2, -1, 3)
    radius = sum(solver.lengths) + np.linalg.norm(cfg["j3_to_horn_m"]) + np.max(
        np.linalg.norm(fingers, axis=-1),
    )
    def bounds(joints):
        tool = tool_pose(solver, joints, 0.0, z, target, cfg)
        corners = fingers @ tool[:3, :3].T + tool[:3, 3]
        return corners.min(axis=1), corners.max(axis=1)

    def check(envelopes, y_start, y_end, extra):
        low, high = np.asarray(envelopes).transpose(1, 0, 2, 3)
        # Include stage tracking tolerance, Z hold tolerance and space between
        # arm samples. The rail direction may lag or lead the entire XY curve.
        margin = cfg["clearance_margin_m"] + extra + np.array([0.0, 0.003, 0.002])
        low = low.reshape(-1, 3) + [0, min(y_start, y_end), 0] - margin
        high = high.reshape(-1, 3) + [0, max(y_start, y_end), 0] + margin
        points = tree.data
        possible = np.flatnonzero(np.all((points >= low.min(axis=0)) & (points <= high.max(axis=0)), axis=1))
        if not len(possible):
            return
        nearby = points[possible]
        hits = np.nonzero(np.any(np.all((nearby >= low[:, None]) & (nearby <= high[:, None]), axis=2), axis=0))[0]
        if len(hits):
            hit = possible[hits[0]]
            record_sweep(frame, "occupied_view_y_sweep", obstacle=sources[hit],
                         tomato_point_m=points[hit].round(5).tolist(), **context)
            raise ValueError("Y-assisted view sweep occupied")

    if order != "parallel":
        held_joints = path.controls[0, 0] if order == "before" else path.controls[-1, -1]
        check([bounds(held_joints)], start_y, goal_y, 0.0)
    arm_start_y = goal_y if order == "before" else start_y
    arm_end_y = goal_y if order == "parallel" else arm_start_y
    for index, segment in enumerate(path.controls):
        max_speed = 3.0 * radius * np.max(np.sum(np.abs(np.diff(segment, axis=0)), axis=1))
        n = max(4, math.ceil(max_speed / 0.004))
        check([bounds(path.sample(index, fraction)) for fraction in np.linspace(0, 1, n + 1)],
              arm_start_y, arm_end_y, max_speed / (2 * n))
    record_sweep(frame)


def certify_opening_segment(frame, q_start, q_end, y, z, solver, geometry,
                            current_degrees, goal_degrees, target, cfg, *, joint_samples=None):
    """Check the roll and finger sweep along the tracker's joint interpolation."""
    current, goal = np.asarray(current_degrees), np.asarray(goal_degrees)
    if joint_samples is None:
        start, end = np.asarray(q_start), np.asarray(q_end)
        along_samples = [0.0] if np.array_equal(start, end) else np.linspace(0.0, 1.0, 5)
        joint_samples = [start + u * (end - start) for u in along_samples]
    roll_steps = math.ceil(abs(goal[0] - current[0]))
    rolls = np.linspace(current[0], goal[0], roll_steps + 1)
    steps = 1 if np.array_equal(current[1:], goal[1:]) else 3
    fingers = np.linspace(current[1:], goal[1:], steps)
    for q in joint_samples:
        tool = tool_pose(solver, q, y, z, target, cfg)
        # Each tip depends only on its own finger angle and the shared roll.
        # Testing every sampled position of each tip covers the very same
        # obstacle points as the Cartesian product, even for asynchronous fingers.
        for roll in rolls:
            for right, left in fingers:
                clear, reason, _ = collision_check(
                    frame, geometry, tool, [roll, right, left], cfg,
                    path="entry_ee_sweep", allow_tip_contact=True,
                )
                if not clear:
                    raise ValueError("EE sweep " + reason)


def certify_deployment(
    frame, q, y, z, solver, geometry, current_degrees, goal_degrees, target, cfg
):
    # Collision checks belong to entry-candidate generation. Re-running a
    # point-cloud check while opening the fingers can reject a candidate using
    # stale/partial depth, so motion phases only retain IK and servo limits.
    return True


def plan_entry_staging(frame, q, y, z, current, plan, solver, geometry, robot, cfg):
    """Find a short prefix with clearance for independent arm, rail, lift and EE timing."""
    q, current, goal = np.asarray(q), np.asarray(current), np.asarray(plan["degrees"])
    target = robot["target"]
    z_goal = float(plan["waypoints"][0]["z_m"])
    tree, _, _ = frame.metadata["tomato_sweep"]  # Include the target during preshape.
    if tree is None:
        return None

    # Bound each finger separately. The two fingers may finish at different
    # times, so their individual sweeps must fit throughout roll travel.
    roll_steps = max(1, math.ceil(abs(goal[0] - current[0]) / 3.0))
    finger_steps = max(1, math.ceil(max(abs(goal[1:] - current[1:])) / 3.0))
    hand = np.asarray([
        geometry.points([roll, right, left]).reshape(2, -1, 3)
        for roll in np.linspace(current[0], goal[0], roll_steps + 1)
        for right, left in np.linspace(current[1:], goal[1:], finger_steps + 1)
    ])
    lower, upper = hand.min(axis=(0, 2)), hand.max(axis=(0, 2))
    corner_signs = np.indices((2, 2, 2)).reshape(3, -1).T
    corners = np.where(corner_signs[None, :, :], upper[:, None, :], lower[:, None, :])
    tip_radius = float(np.max(np.linalg.norm(corners, axis=-1)))
    hand_margin = math.radians(1.5) * (
        (tip_radius if goal[0] != current[0] else 0.0)
        + (geometry.length + np.linalg.norm(geometry.tip_size) if np.any(goal[1:] != current[1:]) else 0.0)
    )
    arm_radius = sum(solver.lengths) + np.linalg.norm(cfg["j3_to_horn_m"]) + tip_radius
    obstacles = tree.data

    def clear(joints, rail):
        joint_steps = max(1, math.ceil(math.degrees(max(abs(joints - q)))))
        swept = []
        for sample in np.linspace(q, joints, joint_steps + 1):
            pose = tool_pose(solver, sample, 0.0, 0.0, target, cfg)
            swept.append(corners @ pose[:3, :3].T + pose[:3, 3])
        swept = np.asarray(swept)
        joint_margin = arm_radius * sum(abs(joints - q)) / (2 * joint_steps)
        margin = cfg["clearance_margin_m"] + hand_margin + joint_margin + 0.003
        low = swept.min(axis=(0, 2)) + [0.0, min(y, rail), min(z, z_goal)] - margin
        high = swept.max(axis=(0, 2)) + [0.0, max(y, rail), max(z, z_goal)] + margin
        return not any(np.any(np.all((obstacles >= lo) & (obstacles <= hi), axis=1))
                       for lo, hi in zip(low, high))

    origin = solver.forward_kinematics(q)
    stage = robot["y_stage_tracking"]
    rail_max = stage.get("goal_max_m", stage["max_position_m"] - stage["upper_margin_m"])
    candidates = []
    for point in plan["waypoints"][:-1]:
        joints = np.asarray(point["joints"])
        end = solver.forward_kinematics(joints)
        if (np.linalg.norm(end[:2] - origin[:2]) > cfg["parallel_entry_staging_m"]
                or max(abs(joints - q)) > math.radians(10.0)):
            break
        if max(abs(joints - q)) > math.radians(0.3):
            candidates.append((joints, end))
    for joints, end in reversed(candidates):
        # Assign up to 10 mm of the planned world-Y displacement to the rail.
        # Keep room above the lower switch for an ordinary position return.
        rail = float(np.clip(y + 0.5 * (end[1] - origin[1]), y - 0.010, y + 0.010))
        if 0.020 <= min(y, rail) and rail <= rail_max and abs(rail - y) > 0.003:
            seed = solver.solve_tracking([end[0], end[1] + y - rail, end[2]], joints)
            if seed.success and max(abs(seed.joints - q)) <= math.radians(10.0) and clear(seed.joints, rail):
                return dict(joints=seed.joints.tolist(), y_m=rail, z_m=z_goal)
        if clear(joints, y):
            return dict(joints=joints.tolist(), z_m=z_goal)
    if abs(z_goal - z) > 0.002 and clear(q, y):
        return dict(joints=q.tolist(), z_m=z_goal)
    return None


def plan_calyx_lift(frame, joints, y, z, degrees, roll_limits, fruit, solver, geometry, robot, cfg):
    """Check a short upward bend at the grasp pose before axial pull."""
    requested = cfg["grasp_calyx_lift_m"]
    maximum = min(requested, robot["z_tracking"]["max_position_m"] - z)
    if maximum < 0.004:
        return dict(reason="insufficient Z clearance to upper limit")
    pose = tool_pose(solver, joints, y, z, robot["target"], cfg)
    target_roll = grasp_roll_target(degrees[0], cfg["grasp_twist_deg"], roll_limits)
    limits = np.sort([degrees[1:], cfg["grasp_close_degrees"]], axis=0)
    finger_samples = max(2, 1 + math.ceil(np.max(limits[1] - limits[0]) / 3))
    tip_poses = [
        (pose[:3, :3] @ centre + pose[:3, 3], pose[:3, :3] @ basis)
        for right, left in np.linspace(*limits, finger_samples)
        for centre, basis in geometry.tip_poses([target_roll, right, left])
    ]
    tree, sources, _ = frame.metadata["tomato_sweep"]
    centre = np.asarray(fruit["centre_world"], dtype=float)
    fruit_clearance = float(fruit.get("sphere_radius_m") or fruit["diameter_m"] / 2)
    fruit_clearance += cfg["position_uncertainty_m"]
    if tree is not None:
        other_fruit = tree.data[[source["class_name"] == "tomato" for source in sources]]
        nearby = other_fruit[np.linalg.norm(other_fruit - centre, axis=1) < fruit_clearance + maximum]
        # Dense fruit can already touch. Allow a lift that opens an existing
        # contact, while rejecting travel farther into a neighbour.
        fruit_floor = np.minimum(np.linalg.norm(nearby - centre, axis=1), fruit_clearance)
        # Include the distance between the sampled finger angles.
        finger_margin = cfg["clearance_margin_m"] + geometry.length * math.radians(2.5)
        samples = math.ceil(maximum / 0.001)
        step_m = maximum / samples
        for dz in np.linspace(step_m, maximum, samples):
            step = np.array([0.0, 0.0, dz])
            if (geometry.nearest_obstacle(
                    tree, ((centre + step, basis) for centre, basis in tip_poses)
                )[0] <= finger_margin
                    or np.any(np.linalg.norm(nearby - (centre + step), axis=1) < fruit_floor - 0.001)):
                maximum = dz - step_m
                break
    if maximum < 0.004:
        return dict(reason="upward path occupied")
    return dict(reason="prechecked", lift_m=float(maximum), start_z_m=float(z), start_y_m=float(y),
                joints=list(joints), start_roll_deg=degrees[0], target_roll_deg=target_roll,
                finger_limits_deg=limits.tolist())


def plan_retreat(joints, y, z, solver, robot, cfg, return_pose):
    """Plan a straight reverse-entry pull, then an arm-only move toward Q1.

    The Y stage may assist the first 50mm pull to preserve the measured hand
    direction. The following 100mm is deliberately arm-only. Both are single
    endpoint moves; if either full distance is unreachable, use the largest
    reachable distance found in 1mm decrements.
    """
    target = robot["target"]
    q = np.asarray(joints, dtype=float)
    if q.shape != (3,) or not np.isfinite(q).all():
        raise ValueError("invalid measured retreat joints")
    _, _, yaw = solver.forward_kinematics(q)
    rotation = tool_rotation(yaw, target["camera_reference_yaw_deg"])
    direction = -rotation[:2, 1]
    direction /= max(float(np.linalg.norm(direction)), 1e-9)
    start_tool = tool_pose(solver, q, y, z, target, cfg)[:3, 3]
    link4 = float(robot["ik_solver_params"]["Link4"]) * 0.001
    horn = rotation @ np.asarray(cfg["j3_to_horn_m"], dtype=float)
    forward = np.array([math.cos(yaw), math.sin(yaw)])

    def solve_tool_xy(tool_xy, stage_y, seed):
        # FK's planar endpoint is one Link4 beyond the J3 axis. Convert a
        # desired tracking_base tool-centre position back to that endpoint.
        fk_world = np.asarray(tool_xy) - horn[:2] + link4 * forward
        return solver.solve_tracking(
            [fk_world[0], fk_world[1] - stage_y, yaw], seed
        )

    requested_pull = min(float(cfg.get("retreat_initial_pull_m", 0.050)),
                         float(cfg.get("retreat_distance_m", 0.050)))
    stage_cfg = robot.get("y_stage_tracking", {})
    stage_max = float(stage_cfg.get(
        "goal_max_m",
        float(stage_cfg.get("max_position_m", 0.450))
        - float(stage_cfg.get("upper_margin_m", 0.010)),
    ))
    pull_solution = pull_stage = pull_distance = None
    for distance_mm in range(round(requested_pull * 1000), 0, -1):
        distance = distance_mm / 1000.0
        desired = start_tool[:2] + direction * distance
        stage_assisted = min(stage_max, max(0.0, y + direction[1] * distance))
        stages = [stage_assisted]
        if abs(stage_assisted - y) > 1e-9:
            stages.append(float(y))
        for stage in stages:
            ik = solve_tool_xy(desired, stage, q)
            if ik.success:
                pull_solution, pull_stage, pull_distance = ik, stage, distance
                break
        if pull_solution is not None:
            break
    if pull_solution is None:
        raise ValueError("reverse-entry pull has no reachable distance")

    # After the first pull, move in XY toward the Q1 axis without moving the
    # rail. Keep the same overall hand yaw and choose the longest reachable
    # endpoint, rather than failing the harvest when 100mm is unavailable.
    pull_tool = start_tool[:2] + direction * pull_distance
    q1_vector = np.array([-pull_tool[0], -(pull_tool[1] - pull_stage)])
    q1_norm = float(np.linalg.norm(q1_vector))
    q1_direction = q1_vector / max(q1_norm, 1e-9)
    requested_q1 = min(float(cfg.get("retreat_q1_distance_m", 0.100)), q1_norm)
    q1_solution = None
    q1_distance = 0.0
    for distance_mm in range(round(requested_q1 * 1000), 0, -1):
        distance = distance_mm / 1000.0
        desired = pull_tool + q1_direction * distance
        ik = solve_tool_xy(desired, pull_stage, pull_solution.joints)
        if ik.success and minimum_joint_margin_deg(ik.joints, solver.limits) >= 1.0:
            q1_solution, q1_distance = ik, distance
            break
    if q1_solution is None:
        # Zero-distance is still a valid endpoint when Q1-directed movement is
        # outside the remaining joint range.
        q1_solution = pull_solution

    return_joints = np.asarray(return_pose["joints"], dtype=float)
    return_y = float(return_pose["y_m"])
    return_z = float(return_pose["z_m"])
    if (return_joints.shape != (3,) or not np.isfinite(return_joints).all()
            or not np.isfinite([return_y, return_z]).all()
            or np.any(return_joints < solver.limits[:, 0])
            or np.any(return_joints > solver.limits[:, 1])):
        raise ValueError("saved truss-arrival pose is invalid")

    pull_waypoint = dict(
        joints=pull_solution.joints.tolist(), z_m=float(z),
        purpose="retreat",
    )
    if abs(pull_stage - y) > 1e-9:
        pull_waypoint["y_m"] = float(pull_stage)
    q1_waypoint = dict(
        joints=q1_solution.joints.tolist(), z_m=float(z), purpose="retreat_q1"
    )
    restore_waypoint = dict(
        joints=return_joints.tolist(), z_m=return_z,
        y_m=return_y, purpose="restore",
    )
    return dict(
        pull_waypoint=pull_waypoint,
        q1_waypoint=q1_waypoint,
        return_waypoint=restore_waypoint,
        requested_m=float(requested_pull),
        planned_m=float(pull_distance),
        q1_requested_m=float(requested_q1),
        q1_planned_m=float(q1_distance),
        stage_used=(abs(pull_stage - y) > 1e-9 or abs(return_y - pull_stage) > 1e-9),
        pull_stage_travel_m=float(pull_stage - y),
        restore_stage_travel_m=float(return_y - pull_stage),
        return_pose_joints=return_joints.tolist(),
    )
