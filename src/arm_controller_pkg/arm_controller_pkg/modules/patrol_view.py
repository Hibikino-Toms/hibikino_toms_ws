"""Calibrated planar camera orbit. No serial I/O, no Y/Z displacement."""
import math
import numpy as np


def scout_coarse_goal(solver, joints, stage_y, target_tracking_m, target_config,
                      standoff_m, height_above_target_m):
    """Convert a D435 target point to a D405 camera and planar tool goal.

    The tracking frame includes the measured Y stage displacement. The D405
    optical origin follows the existing TF convention: FK endpoint minus Link4
    along tool yaw, plus the calibrated depth-origin shift in camera-right.
    Z is the lift/tool reference and uses the configured camera transform.
    """
    q = np.asarray(joints, dtype=float)
    target = np.asarray(target_tracking_m, dtype=float)
    matrix = np.asarray(target_config['camera_to_end_effector'], dtype=float)
    reference = math.radians(float(target_config['camera_reference_yaw_deg']))
    desired_yaw = math.radians(float(target_config['goal_yaw_deg']))
    depth_x = float(target_config.get('camera_depth_origin_x_m', 0.0))
    if (q.shape != (3,) or target.shape != (3,) or matrix.shape != (4, 4) or
            not np.isfinite(np.r_[q, target, stage_y, matrix.ravel(), standoff_m,
                                   height_above_target_m, reference, desired_yaw, depth_x]).all()
            or standoff_m <= 0):
        raise ValueError('invalid D435-to-D405 coarse alignment inputs')
    camera_now = camera_pose(solver, q, stage_y, 0., target_config)[:2, 3]
    distance = float(np.linalg.norm(target[:2]-camera_now))
    if not math.isfinite(distance) or distance < 0.02:
        raise ValueError('D435 target is too close for coarse alignment')
    # Use the same tool yaw as visual tracking. Place the camera on its
    # calibrated forward ray so the target is centered horizontally at handoff.
    angle = desired_yaw-reference
    rotation = np.array([[math.cos(angle), -math.sin(angle)],
                         [math.sin(angle), math.cos(angle)]])
    forward = rotation @ matrix[:2, 2]
    forward_length = np.linalg.norm(forward)
    if forward_length < 1e-9:
        raise ValueError('D405 optical axis has no horizontal projection')
    camera_goal_xy = target[:2] - standoff_m*forward/forward_length
    camera_goal = np.r_[camera_goal_xy, target[2]+height_above_target_m]
    # Existing patrol_view.camera_pose uses the D405 depth-origin shift from
    # q3, and FK endpoint lies Link4 beyond q3.
    tool_xy = (camera_goal_xy - depth_x*(rotation @ matrix[:2, 0]) +
               solver.lengths[3]*np.array([math.cos(desired_yaw), math.sin(desired_yaw)]))
    z_offset = float(matrix[2, 3])
    return dict(tool_x_m=float(tool_xy[0]), tool_y_world_m=float(tool_xy[1]),
                yaw_rad=float(desired_yaw), z_m=float(camera_goal[2]-z_offset),
                camera_goal_tracking_m=camera_goal.tolist(),
                camera_now_tracking_m=[float(camera_now[0]), float(camera_now[1])],
                target_distance_xy_m=distance)


def camera_pose(solver, q, y, z, target, camera_height=.120):
    """Use the signed mount Z offset when camera_height is None."""
    pose = solver.forward_kinematics(q)
    yaw = pose[2]
    a = yaw-math.radians(target['camera_reference_yaw_deg'])
    rz = np.array([[math.cos(a), -math.sin(a), 0],
                   [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    matrix = np.eye(4)
    mount = np.asarray(target['camera_to_end_effector'], dtype=float)
    matrix[:3, :3] = rz @ mount[:3, :3]
    if camera_height is None:
        camera_height = mount[2, 3]
    # FK's endpoint includes Link4 beyond J3. The new mount has a measured
    # optical-origin shift along camera image-left, in addition to its signed
    # vertical offset from the planar arm reference.
    matrix[:3, 3] = [pose[0]-solver.lengths[3]*math.cos(yaw),
                    pose[1]-solver.lengths[3]*math.sin(yaw)+y, z+camera_height]
    matrix[:3, 3] += matrix[:3, 0] * float(
        target.get('camera_depth_origin_x_m', 0.0)
    )
    return matrix


def orbit(solver, q, y, z, target, centre, front_camera, angle_deg, cfg):
    centre = np.asarray(centre, float)
    front = np.asarray(front_camera, float)
    if centre.shape != (3,) or front.shape != (4, 4) or not np.isfinite(centre).all() or not np.isfinite(front).all():
        raise ValueError('invalid hook orbit reference')
    camera_height = cfg.get('camera_height_above_j3_m')
    start_y = float(cfg.get('view_start_y_m', y))
    current = camera_pose(solver, q, start_y, z, target, camera_height)
    radius = np.linalg.norm(front[:2, 3]-centre[:2])
    if not cfg['minimum_view_distance_m'] <= radius <= cfg['maximum_view_distance_m']:
        raise ValueError('hook orbit radius outside configured observation range')
    origin_angle = math.atan2(front[1, 3]-centre[1], front[0, 3]-centre[0])
    end_angle = origin_angle+math.radians(angle_deg)
    start_angle = math.atan2(current[1, 3]-centre[1], current[0, 3]-centre[0])
    delta = solver.wrap(end_angle-start_angle)
    if abs(delta) > math.radians(45) + 1e-9:
        raise ValueError('hook orbit exceeds 45 degree bounded sweep')
    steps = max(1, math.ceil(abs(delta)/math.radians(2)), math.ceil(abs(y-start_y)/.012))
    start_radius = np.linalg.norm(current[:2, 3]-centre[:2]) if start_y != y else radius
    points = []
    seed = np.array(q)
    # No orientation snap at the start: gradually turn toward the fruit.
    initial_yaw = float(sum(q))
    for i in range(1, steps+1):
        u = i/steps
        a = start_angle+u*delta
        rail = start_y + u * (y - start_y)
        r = start_radius + u * (radius - start_radius)
        xy = centre[:2]+r*np.array([math.cos(a), math.sin(a)])
        forward_angle = a+math.pi
        reference_forward = math.atan2(target['camera_to_end_effector'][1][2],
                                      target['camera_to_end_effector'][0][2])
        desired_yaw = forward_angle-reference_forward+math.radians(target['camera_reference_yaw_deg'])
        yaw = initial_yaw+u*solver.wrap(desired_yaw-initial_yaw)
        if cfg.get('use_calibrated_depth_origin', False):
            relative = yaw - math.radians(target['camera_reference_yaw_deg'])
            r = np.array([[math.cos(relative), -math.sin(relative)],
                          [math.sin(relative), math.cos(relative)]])
            optical_x = np.asarray(target['camera_to_end_effector'], dtype=float)[:2, 0]
            xy -= float(target.get('camera_depth_origin_x_m', 0.0)) * (r @ optical_x)
        goal = [xy[0]+solver.lengths[3]*math.cos(yaw),
                xy[1]-rail+solver.lengths[3]*math.sin(yaw), yaw]
        solution = solver.solve_tracking(goal, seed)
        if not solution.success:
            raise ValueError('hook_view_unreachable: '+solution.reason)
        if max(abs(np.asarray(solution.joints)-seed)) > math.radians(15):
            raise ValueError('hook view discontinuous IK branch')
        seed = np.asarray(solution.joints)
        points.append(seed.tolist())
    if np.linalg.norm(camera_pose(solver, seed, y, z, target, camera_height)[:3, 3]-current[:3, 3]) > cfg['maximum_view_displacement_m']:
        raise ValueError('hook view displacement exceeds configured bound')
    return points
