"""Fruit-centred terminal-branch hypotheses, not generic green longest paths.

A reports coarse viewing directions only. B uses HSV without peduncle detections;
C runs exactly B and adds peduncle overlap to ranking. Main-stem always excludes.
A calyx contact is an image hypothesis until independent views agree.
"""
import time
from collections import deque
import cv2
import numpy as np
from scipy.spatial import cKDTree
from skimage.morphology import skeletonize
from vision_pkg.cutting.geometry import deproject, transform
from .support import branch_support, fruit_body


def union_mask(frame, name):
    masks = [d['mask'] for d in frame.detections
             if d['class_name'].lower() == name and d.get('mask') is not None]
    return np.logical_or.reduce(masks) if masks else np.zeros(frame.depth.shape, bool)


def fruit_observations(frame, cfg=None):
    result = []
    for index, d in enumerate(frame.detections):
        if d['class_name'].lower() != 'tomato':
            continue
        mask = d.get('mask')
        if mask is None or np.count_nonzero(mask) < 30:
            result.append(dict(index=index, reason='fruit_mask_required', point=None)); continue
        body = fruit_body(mask, cfg['perception']) if cfg is not None else mask
        points = frame.points(cv2.erode(body.astype(np.uint8), np.ones((3,3),np.uint8)))
        if len(points) < 25:
            result.append(dict(index=index, reason='fruit_depth_missing', point=None)); continue
        # Visible-surface centroid is NOT a measured sphere centre. An algebraic
        # sphere fit is only a tentative centre, with residual/radius recorded.
        points = points[::max(1,len(points)//1500)]
        origin = np.median(points, axis=0)
        local = points-origin
        matrix = np.c_[2*local, np.ones(len(local))]
        solution, _, rank, _ = np.linalg.lstsq(matrix, np.sum(local*local, axis=1), rcond=None)
        centre = origin+solution[:3]
        radius2 = solution[3]+solution[:3]@solution[:3]
        radius = np.sqrt(max(0., radius2))
        residual = float(np.median(abs(np.linalg.norm(points-centre, axis=1)-radius)))
        fitted = rank == 4 and .015 <= radius <= .035 and residual <= .0025
        result.append(dict(index=index, point=centre if fitted else origin,
            surface_point=origin, radius_m=float(radius) if fitted else None,
            fit_residual_m=residual, centre_kind='sphere_fit_tentative' if fitted else 'visible_surface_only',
            reason='depth_supported', front_distance_m=float(np.quantile(
                np.linalg.norm(points-frame.t_map_camera[:3,3],axis=1),.05))))
    return result


def neighbours(skeleton, p):
    y,x = p; h,w = skeleton.shape
    found = []
    for dy in (-1,0,1):
        for dx in (-1,0,1):
            yy,xx = y+dy,x+dx
            if not (dx or dy) or not (0 <= yy < h and 0 <= xx < w) or not skeleton[yy,xx]:
                continue
            # No artificial graph triangle from orthogonal one-pixel corners.
            if dx and dy and (skeleton[y,xx] or skeleton[yy,x]):
                continue
            found.append((yy,xx))
    return found


def analyse(frame, selected, cfg, root_hint=None):
    started = time.perf_counter()
    pcfg = cfg['perception']
    support = branch_support(frame, selected, cfg)
    mask, other, main, ped = (support[k] for k in ('body','other','main','ped'))
    green = support['support']
    skeleton = skeletonize(green)
    contacts = skeleton & support['contact_band']
    surface = frame.points(mask, stride=3)
    tree = cKDTree(surface) if len(surface) else None
    guard = cv2.dilate((other|main).astype(np.uint8),np.ones((5,5),np.uint8))
    # Contract an entire calyx/contact component rather than choosing the top
    # pixel: a rotated fruit's calyx is not necessarily at the top of its bbox.
    count, labels = cv2.connectedComponents(contacts.astype(np.uint8), connectivity=8)
    paths, rejected = [], []
    distance = cv2.distanceTransform((~mask).astype(np.uint8),cv2.DIST_L2,5)
    proposals=[]
    if pcfg.get('fruit_body_enabled',False):
        from .attachment import body_paths
        proposals, rejected = body_paths(skeleton,support,frame,cfg,neighbours,root_hint)
        count=1  # The legacy boundary tracer below is disabled in this mode.
    for label in range(1,count):
        roots = [tuple(p) for p in np.argwhere(labels == label)]
        rootset = set(roots)
        queue = deque((p,[p]) for p in roots)
        seen = set(roots)
        exits = []
        while queue:
            p,path = queue.popleft()
            ns = [q for q in neighbours(skeleton,p) if q not in rootset]
            forward = [q for q in ns if q not in seen]
            if len(path) > 2 and (len(neighbours(skeleton,p)) >= 3 or not forward):
                exits.append(path); continue
            for q in forward:
                if distance[q] < max(0., distance[p]-1.5):
                    continue
                seen.add(q); queue.append((q,path+[q]))
        for path in exits:
            if len(path) < pcfg['min_branch_pixels']:
                rejected.append(dict(pixels=np.asarray(path)[:,::-1],reason='short_calyx_or_sepal'))
                continue
            uv = np.asarray(path)[:,::-1]
            proposals.append(dict(pixels=uv,calyx_pixel=uv[0],root_component=label,
                                  attachment_kind='raw_mask_contact_hypothesis'))
    for proposal in proposals:
        uv=proposal['pixels']
        candidate=metric_path(frame,uv,pcfg)
        candidate.update(proposal,peduncle_support=float(np.mean(ped[uv[:,1],uv[:,0]])))
        if candidate['reason']=='branch_hypothesis':
            gap=float(tree.query(candidate['root_m'])[0]) if tree is not None else float('inf')
            candidate['fruit_attachment_surface_gap_m']=gap
            if gap>pcfg['depth_band_m']+.003:
                candidate['reason']='green_overlap_not_attached_to_target_in_3D'
        if np.any(guard[uv[:,1],uv[:,0]]):
            candidate['reason']='neighbour_fruit_or_main_stem'
        (paths if candidate['reason']=='branch_hypothesis' else rejected).append(candidate)
    # Several exits from a contact are possible sepals/overlaps. Do not choose
    # a path simply because it is longest or the stem model favours it.
    if len(paths) > 1 and not pcfg.get('fruit_body_enabled',False):
        for p in paths:
            p['reason'] = 'ambiguous_calyx_connections'
        rejected.extend(paths); paths = []
    a = dict(method='A',status='NEED_REOBSERVATION',reason='fruit_geometry_only_no_hook_pose',
        next_side=coarse_side(frame,selected), candidates=[])
    if pcfg.get('fruit_body_enabled',False):
        from .attachment import select_paths
        b_paths,_=select_paths(paths,frame,support,cfg,False)
        c_paths,c_rejected=select_paths(paths,frame,support,cfg,True)
        rejected.extend(c_rejected)
    else:
        b_paths=[dict(p,score=1.-min(p['residual_m']/.005,1.)) for p in paths]
        c_paths=sorted([dict(p,score=1.-min(p['residual_m']/.005,1.)+.2*p['peduncle_support'])
                        for p in paths],key=lambda p:-p['score'])
    def method(name, branches):
        return dict(method=name,status='CANDIDATE' if branches else 'NEED_REOBSERVATION',
                    reason='terminal_branch_hypothesis' if branches else 'no_unique_depth_supported_calyx_path',
                    candidates=branches)
    b,c=method('B',b_paths),method('C',c_paths)
    return dict(methods=dict(A=a,B=b,C=c), rejected=rejected,
                support_diagnostics=support['diagnostic'],
                processing_sec=time.perf_counter()-started, _green=green, _body=mask)


def coarse_side(frame,selected):
    u = frame.detections[selected['index']]['center'][0]
    others = [d['center'][0] for i,d in enumerate(frame.detections)
              if i != selected['index'] and d['class_name'].lower() == 'tomato']
    return 'left' if sum(x < u for x in others) < sum(x >= u for x in others) else 'right'


def metric_path(frame,uv,cfg):
    points, pixels = [], []
    for i,(u,v) in enumerate(uv):
        # Only depth on the green skeleton's local support; no bbox/background
        # fallback. A single point never defines either depth or insertion.
        z = frame.depth[v,u]
        if np.isfinite(z) and .03 < z < 1.:
            points.append(deproject([u,v],z,frame.intr)); pixels.append(i)
    if len(points) < cfg['min_depth_samples']:
        return dict(reason='insufficient_branch_depth')
    points = np.asarray(points); pixels = np.asarray(pixels)
    if any(not np.any((pixels >= lo*len(uv)) & (pixels < hi*len(uv))) for lo,hi in ((0,.25),(.25,.75),(.75,1.01))):
        return dict(reason='missing_longitudinal_depth_region')
    if max(np.diff(pixels),default=0) > 4:
        return dict(reason='long_depth_gap')
    if np.max(np.linalg.norm(np.diff(points,axis=0),axis=1)) > cfg['depth_discontinuity_m']:
        return dict(reason='depth_crossing_or_jump')
    return fit_branch(transform(frame.t_map_camera,points),frame,cfg)


def fit_branch(points,frame,cfg):
    """Measured polyline arc length with tangent only at the hook contact.

    Curves are enabled independently for the staged comparison. This does not
    bridge missing observations or infer a branch from a fruit centre.
    """
    points=np.asarray(points,float)
    if len(points)<3:return dict(reason='insufficient_branch_depth')
    distances=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
    keep=np.r_[True,np.diff(distances)>1e-7];points=points[keep];distances=distances[keep]
    if len(points)<3:return dict(reason='insufficient_branch_depth')
    length=float(distances[-1]);retained=cfg['retained_distance_m']
    if not cfg['min_branch_length_m'] <= length <= cfg['max_branch_length_m']:
        return dict(reason='branch_length_outside_bounds',length_m=length)
    if retained >= length-.004:return dict(reason='too_close_to_junction')
    contact=np.array([np.interp(retained,distances,points[:,j]) for j in range(3)])
    fit_points=points
    curvature=0.
    if cfg.get('curve_enabled',False):
        half=cfg['local_axis_window_m']/2
        fit_points=points[abs(distances-retained)<=half]
        if len(fit_points)<3:return dict(reason='insufficient_local_tangent_support')
        # Use 4 mm chords rather than one-pixel derivatives, which amplify
        # depth quantization. Retain sharp bends as ambiguous geometry.
        step=max(.004,cfg['local_axis_window_m']/2)
        samples=np.arange(0,length,step)
        smooth=np.array([[np.interp(s,distances,points[:,j]) for j in range(3)] for s in samples])
        chords=np.diff(smooth,axis=0);norms=np.linalg.norm(chords,axis=1)
        if np.any(norms<step*.25):return dict(reason='curve_backtracks_or_loops')
        directions=chords/norms[:,None]
        turns=np.arccos(np.clip(np.sum(directions[1:]*directions[:-1],axis=1),-1,1))
        if len(turns):
            curvature=float(np.max(turns/step))
            if np.max(turns)>np.radians(cfg['curve_max_turn_deg']) or curvature>1/cfg['curve_min_radius_m']:
                return dict(reason='curve_sharp_bend_or_depth_crossing',curvature_per_m=curvature)
    mean = np.mean(fit_points,axis=0)
    _, _, axes = np.linalg.svd(fit_points-mean,full_matrices=False)
    axis = axes[0]
    if (points[-1]-points[0])@axis < 0:
        axis = -axis
    residuals = np.linalg.norm(np.cross(fit_points-mean,axis),axis=1)
    residual = float(np.quantile(residuals,.9))
    if residual > cfg['line_residual_m']:
        return dict(reason='branch_not_locally_linear',residual_m=residual)
    span=float(np.ptp((fit_points-mean)@axis))
    spread=float(np.degrees(np.arctan2(residual,max(span/2,1e-6))))
    if spread>cfg.get('axis_max_deviation_deg',90.):
        return dict(reason='local_axis_spread_exceeds_tolerance',axis_spread_deg=spread)
    return dict(reason='branch_hypothesis',contact_m=contact,
        root_m=points[0], axis=axis,
        length_m=length,residual_m=residual,retained_distance_m=retained,
        depth_samples=len(points), points_m=points,
        axis_spread_deg=spread,axis_tolerance_deg=cfg.get('axis_max_deviation_deg',90.),
        tangent_kind='local_curve_tangent' if cfg.get('curve_enabled',False) else 'global_line',
        curvature_per_m=curvature,
        evidence='visible_calyx_contact_to_first_junction_not_semantic_ground_truth')
