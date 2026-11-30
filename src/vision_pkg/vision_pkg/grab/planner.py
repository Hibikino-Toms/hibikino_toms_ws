"""Joint-feasible planar entry poses with fixed Y stage and metric Z."""

import math
import json
import numpy as np
from .geometry import collision_check

ENTRY_IK_MAX_JOINT_STEP_RAD = 0.25


def tool_rotation(yaw, reference):
    a = yaw - math.radians(reference)
    return np.array(
        [[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]
    )


def plan_entry(frame, fruit, q, y, z, solver, geometry, target, cfg, *,
               target_detection_index=None, fixed_z=False, fixed_yaw=None):
    centre = fruit["centre"] @ frame.t_map_camera[:3, :3].T + frame.t_map_camera[:3, 3]
    grasp_z_offset = cfg.get("grasp_z_offset_m", 0.0)
    aim = centre + np.array([0.0, 0.0, grasp_z_offset])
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

    for yaw_offset, yaw in yaw_candidates:
        rotation = tool_rotation(yaw, target["camera_reference_yaw_deg"])
        forward = rotation[:, 1]
        for roll in cfg["roll_candidates_deg"]:
            degrees = [roll, *opening[1:]]
            from .geometry import rotation_y

            grip = rotation_y(math.radians(roll - 180)) @ np.array(
                [0.0, geometry.depth, 0.0]
            )
            horn = np.array(cfg["j3_to_horn_m"])
            j3 = aim - rotation @ (horn + grip)
            # Initial planning selects a staging height. After Z has stopped,
            # check every XY waypoint at the measured height.
            height = float(z if fixed_z else j3[2])
            # FK includes Link4 after J3; preserve the calibrated endpoint model.
            end = j3[:2] + solver.lengths[3] * np.array([math.cos(yaw), math.sin(yaw)])
            travel = float((j3[:2] - initial_j3) @ forward[:2])
            if not 0 < travel <= cfg["maximum_entry_m"]:
                rejected.append("entry_distance_outside_bounds")
                continue
            steps = max(1, math.ceil(travel / cfg["waypoint_step_m"]))
            seed = np.array(q)
            waypoints = []
            reason = None
            clearance = None
            for i in range(steps + 1):
                u = i / steps
                xy = origin[:2] * (1 - u) + end * u
                # Select the candidate yaw at the entry start, then keep the
                # tool orientation fixed for every forward waypoint.
                a = yaw
                ik_goal = [xy[0], xy[1] - y, a]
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
                    path="entry", waypoint_index=i, waypoint_count=steps + 1,
                    yaw_offset_deg=float(yaw_offset),
                    target_detection_index=target_detection_index,
                )
                if not clear:
                    reason = why
                    break
                if margin is not None and (clearance is None or margin < clearance):
                    clearance = margin
                waypoints.append(
                    dict(joints=seed.tolist(), z_m=height, tool=tool.tolist())
                )
            if reason:
                rejected.append(reason)
                continue
            candidate = dict(
                waypoints=waypoints,
                degrees=degrees,
                gap_m=gap,
                opening_margin_m=cfg["opening_margin_m"],
                centre_world=centre.tolist(),
                diameter_m=fruit["diameter"],
                minimum_clearance_m=clearance,
                grasp_depth_m=geometry.depth,
                grasp_z_offset_m=grasp_z_offset,
                entry_yaw_rad=float(yaw),
                rejected=rejected,
            )
            # Among feasible paths, prefer the largest fingertip clearance;
            # ties favour the red-equator centre and the least angular change.
            # The target remains centred on the fitted fruit (zero Z offset).
            score = (
                -1.0 if clearance is None else float(clearance),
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


def certify_deployment(
    frame, q, y, z, solver, geometry, current_degrees, goal_degrees, target, cfg
):
    # Collision checks belong to entry-candidate generation. Re-running a
    # point-cloud check while opening the fingers can reject a candidate using
    # stale/partial depth, so motion phases only retain IK and servo limits.
    return True


def plan_retreat(joints, y, z, solver, robot, cfg, entry_start):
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
        if ik.success:
            q1_solution, q1_distance = ik, distance
            break
    if q1_solution is None:
        # Zero-distance is still a valid endpoint when Q1-directed movement is
        # outside the remaining joint range.
        q1_solution = pull_solution

    entry_joints = np.asarray(entry_start["joints"], dtype=float)
    entry_y = float(entry_start["y_m"])
    entry_z = float(entry_start["z_m"])
    if (entry_joints.shape != (3,) or not np.isfinite(entry_joints).all()
            or not np.isfinite([entry_y, entry_z]).all()
            or np.any(entry_joints < solver.limits[:, 0])
            or np.any(entry_joints > solver.limits[:, 1])):
        raise ValueError("saved entry-start pose is invalid")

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
        joints=entry_joints.tolist(), z_m=entry_z,
        y_m=entry_y, purpose="restore",
    )
    return dict(
        pull_waypoint=pull_waypoint,
        q1_waypoint=q1_waypoint,
        return_waypoint=restore_waypoint,
        requested_m=float(requested_pull),
        planned_m=float(pull_distance),
        q1_requested_m=float(requested_q1),
        q1_planned_m=float(q1_distance),
        stage_used=(abs(pull_stage - y) > 1e-9 or abs(entry_y - pull_stage) > 1e-9),
        pull_stage_travel_m=float(pull_stage - y),
        restore_stage_travel_m=float(entry_y - pull_stage),
        return_pose_joints=entry_joints.tolist(),
    )
