"""Body-aware attachment hypotheses from observed skeleton components.

The calyx can project inside a fruit silhouette. Nothing here establishes
biological identity or reconstructs a hidden connection.
"""
from collections import deque
import cv2
import numpy as np


def body_paths(skeleton, support, frame, cfg, neighbours, root_hint=None):
    p=cfg['perception'];body=support['body']
    outside=cv2.distanceTransform((~body).astype(np.uint8),cv2.DIST_L2,5)
    ys,xs=np.nonzero(body)
    if not len(xs):return [],[]
    centre=np.array([np.mean(xs),np.mean(ys)])
    count,labels=cv2.connectedComponents(skeleton.astype(np.uint8),connectivity=8)
    proposals=[];rejected=[]
    hint_camera=None;hint_uv=None
    if root_hint is not None:
        from vision_pkg.cutting.geometry import transform,project
        hint_camera=transform(np.linalg.inv(frame.t_map_camera),np.asarray(root_hint))
        if hint_camera[2]>.03:hint_uv=np.asarray(project(hint_camera,frame.intr))
    for label in range(1,count):
        nodes=[tuple(q) for q in np.argwhere(labels==label)]
        near=[q for q in nodes if body[q] or support['contact_band'][q]]
        if not near or len(nodes)<p['min_branch_pixels']:continue
        # A contact component must have a measured continuation off the body.
        if max(outside[q] for q in nodes)<p.get('attachment_outside_px',8.):continue
        junctions=[q for q in near if body[q] and len(neighbours(skeleton,q))>=3]
        if junctions:
            med=np.median(np.asarray(junctions),axis=0)
            root=min(junctions,key=lambda q:np.linalg.norm(np.asarray(q)-med))
            kind='body_calyx_junction_cluster'
        else:
            root=min(near,key=lambda q:np.linalg.norm(np.asarray(q)[::-1]-centre))
            kind='inward_endpoint_on_body'
        # A stem may terminate at the visible attachment without a connected
        # sepal fan. Prefer that inward endpoint only when it is substantially
        # deeper into the silhouette than the junction cluster (not a tiny
        # sepal tip a few pixels nearer the fruit centre).
        endpoints=[q for q in near if body[q] and len(neighbours(skeleton,q))==1]
        if endpoints and junctions:
            end=min(endpoints,key=lambda q:np.linalg.norm(np.asarray(q)[::-1]-centre))
            advantage=np.linalg.norm(np.asarray(root)[::-1]-centre)-np.linalg.norm(np.asarray(end)[::-1]-centre)
            radius=float(cv2.distanceTransform(body.astype(np.uint8),cv2.DIST_L2,5).max())
            if advantage>radius*p.get('calyx_endpoint_advantage_ratio',.15):
                root=end;kind='inward_endpoint_on_body'
        hint_distance=None
        if hint_uv is not None:
            # Associate to a CURRENT observed skeleton pixel, including its
            # measured depth. Never copy an old 3D point into a missing branch.
            from vision_pkg.cutting.geometry import deproject,transform
            q=min(near,key=lambda q:np.linalg.norm(np.asarray(q)[::-1]-hint_uv))
            point=transform(frame.t_map_camera,deproject(np.asarray(q)[::-1],frame.depth[q],frame.intr))
            separation=float(np.linalg.norm(point-root_hint))
            if separation<=p.get('attachment_hint_gate_m',.004):
                root=q;kind='tracked_attachment_on_current_skeleton';hint_distance=separation
        # Shortest observed graph paths. No gap filling, image interpolation,
        # or prior fruit-centre-to-stem line is used.
        queue=deque([root]);parent={root:None}
        while queue:
            q=queue.popleft()
            for n in neighbours(skeleton,q):
                if n not in parent:parent[n]=q;queue.append(n)
        ends=[q for q in nodes if outside[q]>=p.get('attachment_outside_px',8.) and
              (len(neighbours(skeleton,q))!=2)]
        ends.sort(key=lambda q:-outside[q])
        for end in ends[:p.get('attachment_max_paths',24)]:
            route=[];q=end
            while q is not None:route.append(q);q=parent[q]
            route.reverse()
            if len(route)<p['min_branch_pixels']:continue
            # Keep a local support prefix, ending at an actually observed pixel.
            # A distant common axis must not determine the contact tangent.
            uv=np.asarray(route)[:,::-1]
            z=frame.depth[uv[:,1],uv[:,0]]
            focal=min(frame.intr[:2])
            steps=np.linalg.norm(np.diff(uv,axis=0),axis=1)*(z[:-1]+z[1:])/(2*focal)
            arc=np.r_[0.,np.cumsum(steps)]
            stop=int(np.searchsorted(arc,p.get('attachment_trace_m',.025)))+1
            uv=uv[:stop]
            if len(uv)<p['min_branch_pixels']:continue
            proposals.append(dict(pixels=uv,attachment_kind=kind,
                root_component=label,calyx_pixel=uv[0],attachment_hint_distance_m=hint_distance))
    return proposals,rejected


def select_paths(paths, frame, support, cfg, use_detector=False):
    """Rank measured outward branches; unresolved alternatives stay ambiguous."""
    p=cfg['perception'];body=support['body']
    outside=cv2.distanceTransform((~body).astype(np.uint8),cv2.DIST_L2,5)
    confidence=np.zeros(body.shape,np.float32)
    if use_detector:
        for d in frame.detections:
            if d['class_name'].lower()=='peduncle' and d.get('mask') is not None:
                confidence[d['mask'].astype(bool)]=np.maximum(
                    confidence[d['mask'].astype(bool)],float(d.get('confidence',0.)))
    ranked=[];rejected=[]
    for b in paths:
        uv=b['pixels']
        # Contact must be on a branch leaving the fruit, not a sepal lying on
        # its visible surface. The body contour itself is still uncertain.
        from vision_pkg.cutting.geometry import transform, project
        camera=transform(np.linalg.inv(frame.t_map_camera),np.asarray(b['contact_m']))
        u,v=np.rint(project(camera,frame.intr)).astype(int)
        if not (0<=v<body.shape[0] and 0<=u<body.shape[1]) or body[v,u]:
            rejected.append(dict(b,reason='contact_still_on_fruit_body'));continue
        stem_score=float(np.mean(confidence[uv[:,1],uv[:,0]])) if use_detector else 0.
        outward=float(np.quantile(outside[uv[:,1],uv[:,0]],.75))
        # Outward support and local straightness lead; learned stem confidence
        # ranks candidates only and can never create an unobserved connection.
        b=dict(b,score=min(outward/35.,1.)+.4*stem_score-
               .15*min(b['residual_m']/p['line_residual_m'],1.),
               peduncle_confidence_support=stem_score)
        ranked.append(b)
    ranked.sort(key=lambda b:-b['score'])
    unique=[]
    angle=np.cos(np.radians(p.get('branch_axis_agreement_deg',35.)))
    for b in ranked:
        if any(np.linalg.norm(b['root_m']-a['root_m'])<p['correspondence_gate_m'] and
               np.linalg.norm(b['contact_m']-a['contact_m'])<p['correspondence_gate_m'] and
               abs(b['axis']@a['axis'])>=angle for a in unique):continue
        unique.append(b)
    if len(unique)>1:
        gap=unique[0]['score']-unique[1]['score']
        if gap<p.get('attachment_score_margin',.15):
            rejected.extend(dict(b,reason='ambiguous_calyx_connections') for b in unique)
            return [],rejected
        unique[0]['selection_score_gap']=float(gap)
        rejected.extend(dict(b,reason='lower_rank_outward_branch') for b in unique[1:])
    return unique[:1],rejected
