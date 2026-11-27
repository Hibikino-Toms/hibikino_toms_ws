"""Fuse ONLY observed skeleton edges; missing/occluded gaps stay disconnected.

An observed crossing is a junction, not an instruction to follow the longest
green line. Multiple admissible terminal paths remain ambiguous. No fixture
owner, branch label or ground truth enters this module.
"""
import math
from collections import defaultdict
import cv2
import numpy as np
from scipy.spatial import cKDTree
from skimage.morphology import skeletonize
from vision_pkg.cutting.geometry import transform, project
from .perception import neighbours, fit_branch
from .support import branch_support


def extract(frame, selected, cfg):
    p=cfg['perception']; support=branch_support(frame,selected,cfg)
    mask=support['body'];green=support['support']
    forbidden=support['main']|support['other']
    peduncle=support['ped']
    # Stop before a foreign fruit/common main stem. The safe prefix can remain
    # useful without traversing the forbidden pixels at the far end.
    forbidden=cv2.dilate(forbidden.astype(np.uint8),np.ones((3,3),np.uint8)).astype(bool)
    sk=skeletonize(green&~forbidden)
    thickness=cv2.distanceTransform(green.astype(np.uint8),cv2.DIST_L2,5)
    contacts=sk&support['contact_band']
    if p.get('fruit_body_enabled',False):
        from .attachment import body_paths
        paths,_=body_paths(sk,support,frame,cfg,neighbours)
        contacts[:]=False
        for path in paths:
            u,v=path['calyx_pixel'];contacts[v,u]=True
        contacts=cv2.dilate(contacts.astype(np.uint8),np.ones((3,3),np.uint8)).astype(bool)&sk
    surface=frame.points(mask,stride=2)
    tree=cKDTree(surface) if len(surface) else None
    pixels=[tuple(v) for v in np.argwhere(sk)]
    edges=set(); fragments=[]
    # Trace edges between skeleton nodes. Junction topology is retained below.
    starts=[v for v in pixels if len(neighbours(sk,v))!=2]
    starts+=pixels  # Also include closed components; edge set bounds the work.
    for start in starts:
        for nxt in neighbours(sk,start):
            edge=tuple(sorted((start,nxt)))
            if edge in edges:continue
            edges.add(edge); path=[start,nxt]; previous,current=start,nxt
            while len(neighbours(sk,current))==2:
                ns=[v for v in neighbours(sk,current) if v!=previous]
                if not ns:break
                nxt=ns[0]; edge=tuple(sorted((current,nxt)))
                if edge in edges:break
                edges.add(edge);path.append(nxt);previous,current=current,nxt
            uv=np.asarray(path)[:,::-1]
            z=frame.depth[uv[:,1],uv[:,0]]
            valid=np.isfinite(z)&(z>.03)&(z<1.)
            # Invalid depth splits a fragment. Never use background or bridge
            # an unobserved interval with a synthetic 3D edge.
            runs=np.split(np.flatnonzero(valid),np.flatnonzero(np.diff(np.flatnonzero(valid))>1)+1)
            for run in runs:
                if len(run)<p['fragment_min_pixels']:continue
                uvr=uv[run]
                # Frame.points is raster ordered, so preserve path order using
                # the exact deprojection API rather than relying on that order.
                from vision_pkg.cutting.geometry import deproject
                points=transform(frame.t_map_camera,np.array([deproject(q,frame.depth[q[1],q[0]],frame.intr) for q in uvr]))
                breaks=np.flatnonzero(np.linalg.norm(np.diff(points,axis=0),axis=1)>p['fragment_edge_max_m'])+1
                for ids in np.split(np.arange(len(points)),breaks):
                    if len(ids)<p['fragment_min_pixels']:continue
                    pp=points[ids]; uu=uvr[ids]
                    root=contacts[uu[:,1],uu[:,0]]
                    if tree is not None:root &= tree.query(pp)[0]<=p['depth_band_m']+.003
                    else:root[:]=False
                    widths=2*thickness[uu[:,1],uu[:,0]]*frame.depth[uu[:,1],uu[:,0]]/min(frame.intr[:2])
                    fragments.append(dict(points_m=pp,pixels=uu,root_flags=root,widths_m=widths,
                        peduncle_support=peduncle[uu[:,1],uu[:,0]].astype(float)))
    return fragments


class BranchFusion:
    def __init__(self,cfg):self.cfg=cfg;self.records=[]

    def clear(self):self.records.clear()

    def add(self,frame,selected,fruit_id):
        self.records=[r for r in self.records if r['fruit_id']==fruit_id and
            0<=frame.stamp-r['stamp']<=self.cfg['fusion_window_sec']]
        fragments=extract(frame,selected,self.cfg)
        record=dict(stamp=frame.stamp,fruit_id=fruit_id,fragments=fragments,
                    camera=frame.t_map_camera[:3,3].copy())
        # Same stationary exposure contributes once, never masquerades as a
        # second baseline; replace instead of accumulating its ADC/noise.
        same=next((i for i,r in enumerate(self.records) if np.linalg.norm(r['camera']-record['camera'])<.003),None)
        if same is None:self.records.append(record)
        else:self.records[same]=record
        self.records=self.records[-self.cfg['max_views']:]
        return self.resolve(frame)

    def resolve(self,frame):
        p=self.cfg['perception']; nodes=[]; tangent=[]; roots=[]; views=[]; source_edges=[]
        for vi,rec in enumerate(self.records):
            for frag in rec['fragments']:
                pts=frag['points_m'];off=len(nodes)
                directions=np.gradient(pts,axis=0)
                directions/=np.maximum(np.linalg.norm(directions,axis=1)[:,None],1e-9)
                nodes.extend(pts);tangent.extend(directions);roots.extend(frag['root_flags']);views.extend([vi]*len(pts))
                source_edges.extend((off+i,off+i+1) for i in range(len(pts)-1))
        diagnostic=dict(fragment_count=sum(len(r['fragments']) for r in self.records),views=len(self.records),
                        nodes=len(nodes),source_edges=len(source_edges),merged_nodes=0,
                        reason='insufficient_observed_fragments',paths_considered=0)
        if len(nodes)<3:return [],diagnostic
        if len(nodes)>p['fragment_max_nodes']:
            diagnostic['reason']='fragment_node_budget_exceeded';return [],diagnostic
        nodes=np.asarray(nodes);tangent=np.asarray(tangent);roots=np.asarray(roots);views=np.asarray(views)
        parent=np.arange(len(nodes));lo=nodes.copy();hi=nodes.copy()
        def root(i):
            while parent[i]!=i:parent[i]=parent[parent[i]];i=parent[i]
            return i
        def join(a,b):
            a,b=root(a),root(b)
            if a==b:return
            lower=np.minimum(lo[a],lo[b]);upper=np.maximum(hi[a],hi[b])
            # Bound cluster diameter: transitive close pairs must not collapse
            # an entire overlapping branch to one graph vertex.
            if np.linalg.norm(upper-lower)>p['fragment_merge_m']:return
            first,second=min(a,b),max(a,b);parent[second]=first;lo[first]=lower;hi[first]=upper
        # Exact shared junction endpoints from the same image must retain graph
        # branches. Different-view surface points also need tangent agreement.
        for a,b in sorted(cKDTree(nodes).query_pairs(p['fragment_merge_m'])):
            d=np.linalg.norm(nodes[a]-nodes[b])
            if (d<1e-7 or (views[a]!=views[b] and
                abs(tangent[a]@tangent[b])>=math.cos(math.radians(p['fragment_tangent_gate_deg'])))):
                join(a,b)
        groups=defaultdict(list)
        for i in range(len(nodes)):groups[root(i)].append(i)
        keys=list(groups);compact={k:i for i,k in enumerate(keys)}
        positions=np.array([np.mean(nodes[groups[k]],axis=0) for k in keys])
        rooted={compact[k] for k in keys if np.any(roots[groups[k]])}
        source_views={compact[k]:set(views[groups[k]]) for k in keys}
        graph=defaultdict(set)
        for a,b in source_edges:
            a,b=compact[root(a)],compact[root(b)]
            if a!=b:graph[a].add(b);graph[b].add(a)
        diagnostic['merged_nodes']=len(nodes)-len(positions)
        diagnostic['root_nodes']=len(rooted)
        # Roots touching the same calyx form a seed component; exits are traced
        # outward. Multiple long exits remain ambiguous (including sepals).
        components=[];pending=set(rooted)
        while pending:
            seed=pending.pop();component={seed};stack=[seed]
            while stack:
                a=stack.pop()
                for b in graph[a]&pending:
                    pending.remove(b);component.add(b);stack.append(b)
            components.append(component)
        hypotheses=[];rejects=defaultdict(int)
        for component in components:
            for start in sorted(component):
                for nxt in sorted(graph[start]-component):
                    stack=[([start,nxt],float(np.linalg.norm(positions[nxt]-positions[start])))]
                    while stack:
                        path,length=stack.pop();a=path[-1]
                        ns=graph[a]-set(path)-component
                        if length>p['max_branch_length_m']:continue
                        # Stop at a true branching point, as in the 2D method.
                        # Dense cross-view sampling can have degree>2 but all
                        # successors share a local direction: cluster them.
                        if len(ns)>1:
                            dirs=np.array([positions[b]-positions[a] for b in sorted(ns)])
                            dirs/=np.maximum(np.linalg.norm(dirs,axis=1)[:,None],1e-9)
                            junction=np.min(dirs@dirs.T)<math.cos(math.radians(p['fragment_tangent_gate_deg']))
                        else:junction=False
                        if not ns or junction:
                            if length<p['min_branch_length_m']:continue
                            diagnostic['paths_considered']+=1
                            if diagnostic['paths_considered']>p['fragment_max_paths']:
                                diagnostic['reason']='fragment_path_budget_exceeded';return [],diagnostic
                            branch=fit_branch(positions[path],frame,self.cfg['perception'])
                            if branch['reason']!='branch_hypothesis':rejects[branch['reason']]+=1;continue
                            # Independent *observed root and contact* support;
                            # a root in one view plus an unrelated tail in
                            # another cannot confirm the attachment.
                            contact=branch['contact_m'];support=[]
                            for vi,rec in enumerate(self.records):
                                root_seen=any(vi in source_views[n] for n in path[:2])
                                contact_seen=any(vi in source_views[n] and np.linalg.norm(positions[n]-contact)<.004 for n in path)
                                if root_seen and contact_seen:
                                    v=rec['camera']-contact;v/=np.linalg.norm(v)
                                    if all(v@s<math.cos(math.radians(p['min_view_baseline_deg'])) for s in support):support.append(v)
                            if len(support)<p['min_independent_views']:
                                rejects['fragment_attachment_requires_independent_views']+=1;continue
                            camera_points=transform(np.linalg.inv(frame.t_map_camera),positions[path])
                            uv=np.rint(np.array([project(q,frame.intr) for q in camera_points])).astype(int)
                            # These are projections of accumulated evidence,
                            # not measurements of current image/depth width.
                            branch.update(pixels=uv,calyx_pixel=uv[0],peduncle_support=0.,
                                independent_views=len(support),evidence='observed_edge_multiview_branch_hypothesis',
                                fused=True,stem_diameter_m=None)
                            widths=[]
                            priors=[];path_tree=cKDTree(branch['points_m'])
                            for rec in self.records:
                                for frag in rec['fragments']:
                                    near=np.linalg.norm(frag['points_m']-contact,axis=1)<.004
                                    widths.extend(frag['widths_m'][near])
                                    near_path=path_tree.query(frag['points_m'])[0]<.003
                                    priors.extend(frag.get('peduncle_support',np.zeros(len(near_path)))[near_path])
                            if widths:branch['stem_diameter_m']=float(np.quantile(widths,.9))
                            if priors:branch['peduncle_support']=float(np.mean(priors))
                            hypotheses.append(branch)
                        else:
                            # One representative continuation when cross-view
                            # samples branch into near-identical directions.
                            b=min(ns,key=lambda n:np.linalg.norm(positions[n]-positions[a]))
                            stack.append((path+[b],length+np.linalg.norm(positions[b]-positions[a])))
        # Duplicate routes from the same calyx are not multiple branches.
        unique=[]
        for b in hypotheses:
            if not any(np.linalg.norm(b['root_m']-a['root_m'])<p['correspondence_gate_m'] and
                       np.linalg.norm(b['contact_m']-a['contact_m'])<p['correspondence_gate_m'] and
                       abs(b['axis']@a['axis'])>math.cos(math.radians(p['branch_axis_agreement_deg'])) for a in unique):unique.append(b)
        if len(unique)>1:
            diagnostic['reason']='ambiguous_multiview_calyx_connections';unique=[]
        else:diagnostic['reason']='multiview_branch_hypothesis' if unique else 'no_unique_multiview_path'
        diagnostic['rejections']=dict(rejects)
        return unique,diagnostic
