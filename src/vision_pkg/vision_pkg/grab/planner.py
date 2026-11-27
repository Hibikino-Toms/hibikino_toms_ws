"""Joint-feasible planar entry poses with fixed Y stage and metric Z."""

import math
import json
import numpy as np
from .geometry import collision_check


def tool_rotation(yaw, reference):
    a = yaw - math.radians(reference)
    return np.array(
        [[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]
    )


def plan_entry(frame, fruit, q, y, z, solver, geometry, target, cfg, *,
               target_detection_index=None):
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

    for yaw_offset in cfg["yaw_offsets_deg"]:
        yaw = origin[2] + math.radians(yaw_offset)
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
                h = z * (1 - u) + j3[2] * u
                a = origin[2] + u * solver.wrap(yaw - origin[2])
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
                if max(abs(solution.joints - seed)) > 0.25:
                    reason = "IK_branch_jump"
                    break
                seed = np.array(solution.joints)
                tool = tool_pose(solver, seed, y, h, target, cfg)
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
                    dict(joints=seed.tolist(), z_m=float(h), tool=tool.tolist())
                )
            if reason:
                rejected.append(reason)
                continue
            return dict(
                waypoints=waypoints,
                degrees=degrees,
                gap_m=gap,
                opening_margin_m=cfg["opening_margin_m"],
                centre_world=centre.tolist(),
                diameter_m=fruit["diameter"],
                minimum_clearance_m=clearance,
                grasp_depth_m=geometry.depth,
                grasp_z_offset_m=grasp_z_offset,
                rejected=rejected,
            )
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
    tool = tool_pose(solver, q, y, z, target, cfg)
    count = max(1, math.ceil(max(abs(np.asarray(goal_degrees) - current_degrees)) / 2))
    for i, degrees in enumerate(np.linspace(current_degrees, goal_degrees, count + 1)):
        clear, reason, _ = collision_check(
            frame, geometry, tool, degrees, cfg,
            path="opening_roll", waypoint_index=i, waypoint_count=count + 1,
        )
        if not clear:
            raise ValueError("opening/roll sweep " + reason)
    return True


def plan_retreat(joints, y, z, solver, robot, cfg, entry_start):
    """Plan the pull and the separate return to be run after release."""
    target = robot["target"]
    x, local_y, yaw = solver.forward_kinematics(joints)
    direction = -tool_rotation(yaw, target["camera_reference_yaw_deg"])[:2, 1]
    start = np.array([x, local_y + y])
    pull_distance = min(
        float(cfg.get("retreat_initial_pull_m", 0.050)),
        float(cfg.get("retreat_distance_m", 0.200)),
    )
    world = start + direction * pull_distance

    # Let the Y rail take the world-Y component when possible. The
    # pull remains a single endpoint command; no intermediate arm waypoints
    # are emitted. Fall back to arm-only Y motion if the assisted endpoint is
    # outside IK limits.
    stage_cfg = robot.get("y_stage_tracking", {})
    stage_max = float(stage_cfg.get(
        "goal_max_m",
        float(stage_cfg.get("max_position_m", 0.450))
        - float(stage_cfg.get("upper_margin_m", 0.010)),
    ))
    assisted_y = min(
        stage_max,
        max(0.0, y + float(direction[1] * pull_distance)),
    )
    candidates = [assisted_y]
    if abs(assisted_y - y) > 1e-9:
        candidates.append(float(y))
    pull_solution = None
    pull_stage = None
    for stage in candidates:
        ik = solver.solve_tracking([world[0], world[1] - stage, yaw], joints)
        if ik.success:
            pull_solution, pull_stage = ik, stage
            break
    if pull_solution is None:
        raise ValueError("50 mm reverse-entry pull is outside IK or joint limits")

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
    restore_waypoint = dict(
        joints=entry_joints.tolist(), z_m=entry_z,
        y_m=entry_y, purpose="restore",
    )
    return dict(
        pull_waypoint=pull_waypoint,
        return_waypoint=restore_waypoint,
        requested_m=float(pull_distance),
        planned_m=float(pull_distance),
        stage_used=(abs(pull_stage - y) > 1e-9 or abs(entry_y - pull_stage) > 1e-9),
        pull_stage_travel_m=float(pull_stage - y),
        restore_stage_travel_m=float(entry_y - pull_stage),
        return_pose_joints=entry_joints.tolist(),
    )
