"""Explicit hook aperture, body sweep, capture and pull checks. No actuation."""
import math
import numpy as np
from scipy.spatial.transform import Rotation
from vision_pkg.cutting.geometry import transform


def unit(v):
    v=np.asarray(v,float); n=np.linalg.norm(v)
    if n < 1e-9: raise ValueError('degenerate axis')
    return v/n


def pose(point,rotation):
    return dict(position_m=np.asarray(point).tolist(),quaternion_xyzw=Rotation.from_matrix(rotation).as_quat().tolist())


def missing_calibration(cfg):
    c,h=cfg['calibration'],cfg['hook']
    missing=[key for key in ('hand_eye_verified','roll_verified','depth_error_verified') if c[key] is not True]
    missing += ['j3_to_camera_matrix'] if c['j3_to_camera_matrix'] is None else []
    missing += ['roll_radians_per_count'] if c['roll_radians_per_count'] is None else []
    missing += ['camera_from_opening_rotation_at_roll_reference'] if c['camera_from_opening_rotation_at_roll_reference'] is None else []
    missing += ['shape_verified'] if h['shape_verified'] is not True else []
    missing += [key for key in ('opening_height_m','body_depth_m','barb_capture_interval_m',
        'body_spheres_local_m','deployment_spheres_local_m','closed_spheres_local_m','pull_distance_m') if h[key] is None]
    return missing


def sweep(evidence,spheres,rot,origins,margin):
    if spheres is None: return dict(clear=None,reason='geometry_not_measured',minimum_clearance_m=None)
    if len(spheres)==0:return dict(clear=False,reason='empty_tool_geometry',minimum_clearance_m=None)
    minimum=None
    for sphere in spheres:
        if len(sphere)!=4 or not np.isfinite(sphere).all() or sphere[3]<=0:
            return dict(clear=False,reason='invalid_sphere_geometry',minimum_clearance_m=None)
        centers=np.asarray(origins)+rot@np.asarray(sphere[:3])
        clear,reason,gap=evidence.free(centers,float(sphere[3])+margin)
        minimum=gap if minimum is None else (minimum if gap is None else min(minimum,gap))
        if not clear: return dict(clear=False,reason=reason,minimum_clearance_m=minimum)
    return dict(clear=True,reason='observed_free',minimum_clearance_m=minimum)


def candidates(branch,frame,cfg,evidence,independent_views):
    h=cfg['hook']; contact=np.asarray(branch['contact_m']); axis=unit(branch['axis'])
    margin=h['position_uncertainty_m']+h['depth_uncertainty_m']+h['clearance_margin_m']
    # Width is estimated on the supported green path, not from fruit diameter.
    uv=branch['pixels']; width_samples=[]
    import cv2
    hsv=cv2.cvtColor(frame.rgb,cv2.COLOR_BGR2HSV)
    green=cv2.inRange(hsv,np.array(cfg['perception']['hsv_lower']),np.array(cfg['perception']['hsv_upper']))
    dt=cv2.distanceTransform(green,cv2.DIST_L2,5)
    if not branch.get('fused'):
        for u,v in uv:
            if not (0<=u<frame.depth.shape[1] and 0<=v<frame.depth.shape[0]):continue
            z=frame.depth[v,u]
            if np.isfinite(z) and z>0:
                from vision_pkg.cutting.geometry import deproject
                point=transform(frame.t_map_camera,deproject([u,v],z,frame.intr))
                if np.linalg.norm(point-contact)<=cfg['perception'].get('local_axis_window_m',.008)/2:
                    width_samples.append(2*dt[v,u]*z/min(frame.intr[:2]))
    diameter=branch.get('stem_diameter_m') if branch.get('fused') else (float(np.quantile(width_samples,.9)) if width_samples else None)
    aperture=(diameter is not None and diameter+2*margin < h['opening_width_m'])
    output=[]
    forward=frame.t_map_camera[:3,2]
    for angle in (0.,-20.,20.):
        yaw=Rotation.from_rotvec(frame.t_map_camera[:3,1]*math.radians(angle)).as_matrix()
        direction=yaw@forward
        direction=direction-axis*(direction@axis)
        if np.linalg.norm(direction)<.15: continue
        z=unit(direction); y=axis; x=unit(np.cross(y,z)); y=unit(np.cross(z,x))
        rot=np.column_stack((x,y,z))
        # Opening's FRONT reaches the stem at end. A separate capture test must
        # still prove the stem lies behind the barb after closure/pull.
        end=contact; start=end-h['insertion_m']*z
        steps=int(np.ceil(h['insertion_m']/h['sweep_sample_m']))+1
        origins=np.linspace(start,end,steps)
        body=sweep(evidence,h['body_spheres_local_m'],rot,origins,margin)
        deployment=sweep(evidence,h['deployment_spheres_local_m'],rot,[start],margin)
        closed=sweep(evidence,h['closed_spheres_local_m'],rot,[end],margin)
        foreign=foreign_branch_capture(branch,rot,end,cfg,evidence,margin)
        reference=cfg['calibration']['camera_from_opening_rotation_at_roll_reference']
        reach=dict(clear=None,reason='hand_eye_or_reference_roll_orientation_missing')
        if reference is not None and cfg['calibration']['hand_eye_verified']:
            camera_rot=rot@np.asarray(reference).T
            camera_origin=start-camera_rot@np.asarray(cfg['calibration']['camera_to_opening_optical_m'])
            rail=camera_rot@np.asarray(cfg['calibration']['rail_axis_optical'])
            feasible=ik_camera(camera_origin,camera_rot,cfg) if np.linalg.norm(rail-z)<.001 else False
            reach=dict(clear=feasible,reason='endpoint_IK_only_not_path_or_velocity_certificate')
        pull_distance=h['pull_distance_m']
        pull=sweep(evidence,h['closed_spheres_local_m'],rot,
            np.linspace(end,end-z*pull_distance,int(np.ceil(pull_distance/h['sweep_sample_m']))+1),margin
        ) if pull_distance is not None else dict(clear=None,reason='pull_distance_not_measured',minimum_clearance_m=None)
        # Two nominal lateral rails visualize known 27/20 mm widths. They are
        # NOT a substitute for the curved tips, mounting block or deployment.
        nominal=[[-(h['outer_width_m']+h['opening_width_m'])/4,0,0,(h['outer_width_m']-h['opening_width_m'])/4],
                  [(h['outer_width_m']+h['opening_width_m'])/4,0,0,(h['outer_width_m']-h['opening_width_m'])/4]]
        nominal_check=sweep(evidence,nominal,rot,origins,margin)
        missing=missing_calibration(cfg)
        reasons=[]
        if not aperture: reasons.append('stem_diameter_plus_uncertainty_exceeds_opening')
        if independent_views < cfg['perception']['min_independent_views']: reasons.append('independent_view_confirmation_required')
        for name,check in [('body',body),('deployment',deployment),('closure',closed),('pull',pull),
                           ('other_branch_capture',foreign),('endpoint_IK',reach)]:
            if check['clear'] is False: reasons.append(name+':'+check['reason'])
        if missing: reasons.append('uncalibrated:'+','.join(missing))
        # At the nominal front plane a stem is not proven captured. Exact barb
        # profile/capture interval remains a separate gate even with open width.
        interval=h['barb_capture_interval_m']
        capture_ok=(interval is not None and len(interval)==2 and
                    interval[0]+margin < 0 < interval[1]-margin and aperture)
        if not capture_ok: reasons.append('barb_capture_not_proven_at_front_plane')
        # Same aperture may include a second stem. Without semantic connected
        # branch volumes plus full closure observations this stays unresolved.
        if foreign['clear'] is None:reasons.append('other_branch_capture_unknown')
        if reach['clear'] is None:reasons.append('full_tool_IK_pending_calibration')
        reasons.append('trajectory_and_joint_dynamics_not_certified_in_read_only_mode')
        status='GEOMETRY_OR_CALIBRATION_PENDING' if missing else 'NEED_REOBSERVATION'
        output.append(dict(status=status,reason=reasons,fruit_id=branch.get('fruit_id'),
            attachment_kind=branch.get('attachment_kind','observed_multiview_attachment'),
            axis_spread_deg=branch.get('axis_spread_deg'),
            axis_tolerance_deg=cfg['perception'].get('axis_max_deviation_deg'),
            frame_id=frame.frame_id,stamp=frame.stamp,units=dict(position='m',angle='rad'),
            contact_m=contact,stem_axis=y,opening_width_axis=x,opening_normal=z,
            insertion_direction=z,pull_direction=-z,start_pose=pose(start,rot),end_pose=pose(end,rot),
            insertion_m=h['insertion_m'],insertion_acceptance_m=h['insertion_acceptance_m'],
            roll_radians=None,rotation_matrix=rot,stem_diameter_estimate_m=diameter,
            opening_fits=bool(aperture),capture_proven=bool(capture_ok),
            independent_views=independent_views,outer_width_m=h['outer_width_m'],
            opening_width_m=h['opening_width_m'],checks=dict(body=body,deployment=deployment,
            closure=closed,pull=pull,other_branch_capture=foreign,endpoint_IK=reach,
            nominal_width_only=nominal_check),motion_permitted=False,
            attachment_verified=False,detachment_verified=False))
    return output


def foreign_branch_capture(branch,rot,end,cfg,evidence,margin):
    """Reject extra visible green/main-stem points in the capture core.

    Absence of such points does not prove safety behind occlusions or outside
    the measured planar capture region. This cannot be used as an approval.
    """
    import cv2
    from scipy.spatial import cKDTree
    tree=cKDTree(branch['points_m'])
    h=cfg['hook'];extra=0
    for frame in evidence.frames:
        hsv=cv2.cvtColor(frame.rgb,cv2.COLOR_BGR2HSV)
        green=cv2.inRange(hsv,np.array(cfg['perception']['hsv_lower']),np.array(cfg['perception']['hsv_upper'])).astype(bool)
        points=frame.points(green,stride=2)
        if not len(points):continue
        local=(points-np.asarray(end))@rot
        inside=(abs(local[:,0])<h['capture_width_m']/2+margin)&(abs(local[:,1])<h['claw_thickness_m']/2+margin)
        inside&=(local[:,2]>=-h['capture_depth_m']-margin)&(local[:,2]<=margin)
        # Only the measured target polyline is intentional contact. Other green
        # surfaces are obstacles, including leaves/other branches.
        other=tree.query(points)[0] > cfg['perception']['line_residual_m']+.002
        extra+=int(np.count_nonzero(inside&other))
    return dict(clear=False if extra else None,extra_observed_points=extra,
        reason='another_green_surface_in_capture_core' if extra else 'no_extra_surface_seen_but_occluded_capture_volume_unknown')


def view_plan(centre,frame,cfg,front_forward=None):
    """Ideal views and 3R+stage/Z IK check when actual hand-eye exists.

    A pitch-free planar arm cannot point DOWN towards the centre from above.
    This is reported instead of silently inventing a pitch joint.
    """
    v=cfg['views']; output=[]; centre=np.asarray(centre)
    # Horizontal front reference follows current camera forward.
    forward=np.asarray(front_forward).copy() if front_forward is not None else frame.t_map_camera[:3,2].copy()
    forward[2]=0
    if np.linalg.norm(forward)<.1: forward=np.array([0.,1.,0.])
    forward=unit(forward)
    for angle in v['azimuths_deg']:
        a=math.radians(angle); r=Rotation.from_euler('z',a).as_matrix()
        direction=r@forward
        for height in v['height_offsets_m']:
            horizontal=math.sqrt(max(0.,v['distance_m']**2-height**2))
            origin=centre-horizontal*direction+np.array([0,0,height])
            aim=unit(centre-origin)
            right=unit(np.cross(aim,[0,0,1])); down=unit(np.cross(aim,right))
            rot=np.column_stack((right,down,aim))
            missing=[]
            if not cfg['calibration']['hand_eye_verified']: missing.append('hand_eye_not_measured')
            if not v['pitch_available'] and abs(aim[2])>.01: missing.append('requires_unavailable_pitch')
            feasible=ik_camera(origin,rot,cfg) if not missing else None
            if feasible is False: missing.append('joint_stage_or_z_limit')
            output.append(dict(azimuth_deg=angle,height_above_centre_m=height,
                distance_m=v['distance_m'],pose=pose(origin,rot),ideal=True,
                executable=False,reachability='pending' if feasible is None else bool(feasible),
                reasons=missing or ['tool_collision_path_not_certified'],
                # An achievable horizontal-looking alternative needs FOV/depth
                # verification rather than being called centre-pointing.
                horizontal_look_alternative=dict(position_m=origin,points_at_centre=False)))
    return output


def ik_camera(origin,rot,cfg):
    """Check endpoints only; does NOT certify a path or provide motor commands."""
    mount=cfg['calibration']['j3_to_camera_matrix']
    if mount is None: return None
    mount=np.asarray(mount,float)
    t=np.eye(4); t[:3,:3]=rot; t[:3,3]=origin
    j3=t@np.linalg.inv(mount)
    # J3 local z vertical, no pitch/roll actuator in current 3R kinematics.
    if not np.allclose(j3[:3,2],[0,0,1],atol=.01): return False
    if not cfg['views']['z_bounds_m'][0] <= j3[2,3] <= cfg['views']['z_bounds_m'][1]: return False
    yaw=math.atan2(j3[1,0],j3[0,0]); l1,l2=cfg['views']['links_m']
    limits=np.radians(cfg['views']['joint_limits_deg'])
    for stage in np.linspace(*cfg['views']['stage_bounds_m'],150):
        x,y=j3[0,3],j3[1,3]-stage
        c=(x*x+y*y-l1*l1-l2*l2)/(2*l1*l2)
        if abs(c)>1: continue
        for sign in (-1,1):
            q2=sign*math.acos(c); q1=math.atan2(y,x)-math.atan2(l2*math.sin(q2),l1+l2*math.cos(q2))
            for winding in (-1,0,1):
                q=np.array([q1+2*math.pi*winding,q2,yaw-q1-q2-2*math.pi*winding])
                if np.all(q>=limits[:,0]) and np.all(q<=limits[:,1]): return True
    return False


def rank_views(choices,interest,evidence,cfg,side='right'):
    """Predict occlusion of unresolved branch samples from observed surfaces.

    This is an offline next-view heuristic, not a free-space certificate. New
    rays and their hidden volumes are explicitly unobserved until acquisition.
    No ground truth or future image enters the ranking.
    """
    if not choices:return []
    interest=np.asarray(interest,float).reshape(-1,3)
    if len(interest)>16:interest=interest[np.linspace(0,len(interest)-1,16).astype(int)]
    vcfg=cfg['views'];weight=vcfg['visibility_novelty_weight']
    for choice in choices:
        origin=np.asarray(choice['pose']['position_m']);blocked=0;tested=0
        if evidence.tree is not None:
            for endpoint in interest:
                delta=endpoint-origin;length=np.linalg.norm(delta)
                if length<.015:continue
                # Ignore only the immediate target surface at the endpoint.
                rays=origin+np.arange(.005,length-.006,vcfg['visibility_sample_m'])[:,None]*delta/length
                if len(rays):
                    tested+=1
                    blocked+=int(np.any(evidence.tree.query(rays)[0]<vcfg['visibility_obstacle_radius_m']))
        novelty=min((np.linalg.norm(origin-f.t_map_camera[:3,3]) for f in evidence.frames),default=0.)
        visible=1-blocked/tested if tested else 0.
        choice['visibility_prediction']=dict(target_samples=tested,blocked_samples=blocked,
            visible_fraction_of_observed_samples=visible,unobserved_rays_remain_unknown=True,
            basis='accumulated_observed_surfaces_not_future_RGBD')
        choice['view_score']=visible+weight*min(novelty/.1,1.)
        choice['view_score']-=.02*abs(choice['height_above_centre_m']-.08)/.02
        choice['view_score']-=.005*abs(choice['azimuth_deg'])/20
    preferred=-1 if side=='left' else 1
    choices.sort(key=lambda c:(-c['view_score'],c['azimuth_deg']*preferred<0,abs(c['azimuth_deg'])))
    return choices
