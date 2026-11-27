"""Calibrated planar camera orbit. No serial I/O, no Y/Z displacement."""
import math
import numpy as np


def camera_pose(solver, q, y, z, target, camera_height=.120):
    pose = solver.forward_kinematics(q)
    yaw = pose[2]
    a = yaw-math.radians(target['camera_reference_yaw_deg'])
    rz = np.array([[math.cos(a), -math.sin(a), 0],
                   [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    matrix = np.eye(4)
    matrix[:3, :3] = rz @ np.array(target['camera_to_end_effector'])[:3, :3]
    # Operator measurement: camera optical centre is 120 mm above J3,
    # with no planar displacement. FK's endpoint includes Link4 beyond J3.
    matrix[:3, 3] = [pose[0]-solver.lengths[3]*math.cos(yaw),
                    pose[1]-solver.lengths[3]*math.sin(yaw)+y, z+camera_height]
    return matrix


def orbit(solver, q, y, z, target, centre, front_camera, angle_deg, cfg):
    centre = np.asarray(centre, float)
    front = np.asarray(front_camera, float)
    if centre.shape != (3,) or front.shape != (4, 4) or not np.isfinite(centre).all() or not np.isfinite(front).all():
        raise ValueError('invalid hook orbit reference')
    current = camera_pose(solver, q, y, z, target, cfg['camera_height_above_j3_m'])
    radius = np.linalg.norm(front[:2, 3]-centre[:2])
    if not cfg['minimum_view_distance_m'] <= radius <= cfg['maximum_view_distance_m']:
        raise ValueError('hook orbit radius outside configured observation range')
    origin_angle = math.atan2(front[1, 3]-centre[1], front[0, 3]-centre[0])
    end_angle = origin_angle+math.radians(angle_deg)
    start_angle = math.atan2(current[1, 3]-centre[1], current[0, 3]-centre[0])
    delta = solver.wrap(end_angle-start_angle)
    if abs(delta) > math.radians(45):
        raise ValueError('hook orbit exceeds 45 degree bounded sweep')
    steps = max(1, math.ceil(abs(delta)/math.radians(2)))
    points = []
    seed = np.array(q)
    # No orientation snap at the start: gradually turn toward the fruit.
    initial_yaw = float(sum(q))
    for i in range(1, steps+1):
        u = i/steps
        a = start_angle+u*delta
        xy = centre[:2]+radius*np.array([math.cos(a), math.sin(a)])
        forward_angle = a+math.pi
        reference_forward = math.atan2(target['camera_to_end_effector'][1][2],
                                      target['camera_to_end_effector'][0][2])
        desired_yaw = forward_angle-reference_forward+math.radians(target['camera_reference_yaw_deg'])
        yaw = initial_yaw+u*solver.wrap(desired_yaw-initial_yaw)
        goal = [xy[0]+solver.lengths[3]*math.cos(yaw),
                xy[1]-y+solver.lengths[3]*math.sin(yaw), yaw]
        solution = solver.solve_tracking(goal, seed)
        if not solution.success:
            raise ValueError('hook_view_unreachable: '+solution.reason)
        if max(abs(np.asarray(solution.joints)-seed)) > math.radians(15):
            raise ValueError('hook view discontinuous IK branch')
        seed = np.asarray(solution.joints)
        points.append(seed.tolist())
    if np.linalg.norm(camera_pose(solver, seed, y, z, target,cfg['camera_height_above_j3_m'])[:3, 3]-current[:3, 3]) > cfg['maximum_view_displacement_m']:
        raise ValueError('hook view displacement exceeds configured bound')
    return points
