"""Bounded multi-view evidence. Occluded/missing/out-of-frustum samples are UNKNOWN."""
import math
import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial import cKDTree
from vision_pkg.cutting.geometry import transform, project


class FruitMap:
    def __init__(self,cfg):
        self.cfg=cfg; self.tracks={}; self.next_id=1; self.revision=0

    def update(self, observations, stamp):
        self.tracks={k:v for k,v in self.tracks.items() if stamp-v['seen'] <= self.cfg['expiry_sec']}
        valid=[o for o in observations if o.get('point') is not None]
        ids=list(self.tracks)
        if ids and valid:
            costs=np.array([[np.linalg.norm(self.tracks[k]['point']-o['point']) for o in valid] for k in ids])
            rows,cols=linear_sum_assignment(costs)
            matched=set()
            for r,c in zip(rows,cols):
                values=np.sort(costs[:,c])
                # Identity ambiguity does not create a new target under a new ID.
                if len(values)>1 and values[1]-values[0] < self.cfg['ambiguity_m']:
                    valid[c]['association']='ambiguous'; matched.add(c); continue
                if costs[r,c] <= self.cfg['gate_m']:
                    k=ids[r]; previous=self.tracks[k]
                    if costs[r,c] > self.cfg['scene_motion_m']:
                        self.revision+=1
                    self.tracks[k]=dict(valid[c],seen=stamp,id=k,
                        point=.6*previous['point']+.4*valid[c]['point'])
                    valid[c].update(id=k,association='matched'); matched.add(c)
            pending=[o for c,o in enumerate(valid) if c not in matched]
        else:
            pending=valid
        for o in pending:
            k=self.next_id; self.next_id+=1
            o.update(id=k,association='new')
            self.tracks[k]=dict(o,seen=stamp)
        return observations


class Evidence:
    def __init__(self,cfg):
        self.cfg=cfg; self.frames=[]; self.branches=[]; self.cloud=np.empty((0,3)); self.tree=None; self._view_points={}

    def clear(self):
        self.frames.clear(); self.branches.clear(); self.cloud=np.empty((0,3)); self.tree=None; self._view_points={}

    def add(self,frame):
        self.frames=[f for f in self.frames if 0 <= frame.stamp-f.stamp <= self.cfg['fusion_window_sec']]
        if self.frames:
            last=self.frames[-1]
            translation=np.linalg.norm(frame.t_map_camera[:3,3]-last.t_map_camera[:3,3])
            angle=math.acos(np.clip((np.trace(last.t_map_camera[:3,:3].T@frame.t_map_camera[:3,:3])-1)/2,-1,1))
            if translation < .003 and angle < math.radians(2):
                self.frames[-1]=frame
            else:
                self.frames.append(frame)
        else:
            self.frames.append(frame)
        self.frames=self.frames[-self.cfg['max_views']:]
        points_by_view = {}
        for view in self.frames:
            points = self._view_points.get(id(view))
            if points is None:
                points = view.points(stride=8)
            points_by_view[id(view)] = points
        self._view_points = points_by_view
        points = list(points_by_view.values())
        cloud=np.concatenate(points) if points else np.empty((0,3))
        # One representative per 1 mm occupied voxel. No unmeasured voxel is
        # marked free by this downsampling.
        if len(cloud):
            _,indices=np.unique(np.floor(cloud/.001).astype(np.int32),axis=0,return_index=True)
            cloud=cloud[indices]
        self.cloud=cloud; self.tree=cKDTree(cloud) if len(cloud) else None

    def supports(self,fruit_id,candidate,frame):
        cfg=self.cfg['perception']
        self.branches=[b for b in self.branches if 0 <= frame.stamp-b['stamp'] <= self.cfg['fusion_window_sec']]
        # Compare positions AND axis, with camera baseline about the contact.
        view=frame.t_map_camera[:3,3]-candidate['contact_m']; view/=np.linalg.norm(view)
        matches=[]
        for b in self.branches:
            if b['fruit_id'] != fruit_id: continue
            same=(np.linalg.norm(b['contact']-candidate['contact_m']) <= cfg['correspondence_gate_m']
                  and np.linalg.norm(b['root']-candidate['root_m']) <= cfg['correspondence_gate_m']
                  and abs(b['axis']@candidate['axis']) >= math.cos(math.radians(cfg['branch_axis_agreement_deg'])))
            if same: matches.append(b)
        independent=[]
        for b in matches+[dict(view=view,stamp=frame.stamp)]:
            if all(b['view']@v < math.cos(math.radians(cfg['min_view_baseline_deg'])) for v in independent):
                independent.append(b['view'])
        self.branches.append(dict(fruit_id=fruit_id,contact=candidate['contact_m'].copy(),
            root=candidate['root_m'].copy(),axis=candidate['axis'].copy(),view=view,stamp=frame.stamp))
        self.branches=self.branches[-150:]
        return len(independent)

    def free(self,points,radius,ignore_sphere=None):
        """Observed distance must lie BEHIND a full radius, not behind its centre.

        Every point needs a valid supporting ray; a foreground surface in any
        view vetoes it only through occupied-point distance, not through the
        occluded ray (another view may see around that occluder).
        """
        points=np.asarray(points,float)
        if not len(points) or self.tree is None: return False,'no_observed_space',None
        distances, nearest = self.tree.query(points)
        if ignore_sphere is not None:
            centre, fruit_radius = ignore_sphere
            ignored = np.linalg.norm(self.cloud - centre, axis=1) <= fruit_radius
            bound = radius + np.sqrt(3)*.001
            replace = ignored[nearest] & (distances <= bound)
            for i, nearby in zip(np.flatnonzero(replace),
                                 self.tree.query_ball_point(points[replace], bound)):
                other = np.asarray(nearby, dtype=int)
                other = other[~ignored[other]]
                distances[i] = min(
                    np.linalg.norm(self.cloud[other] - points[i], axis=1),
                    default=np.nextafter(bound, np.inf),
                )
        # A representative point can lie up to one voxel diagonal away from a
        # discarded surface sample. Reserve that distance instead of calling a
        # downsampled nearest-neighbour result exact surface clearance.
        minimum=float(np.min(distances)-radius-np.sqrt(3)*.001)
        if minimum <= 0: return False,'occupied_sweep',minimum
        covered=np.zeros(len(points),bool)
        for f in self.frames:
            local=transform(np.linalg.inv(f.t_map_camera),points)
            for i,p in enumerate(local):
                if covered[i] or p[2] <= radius: continue
                uv=np.asarray(project(p,f.intr))
                if not np.isfinite(uv).all(): continue
                footprint=int(np.ceil(max(f.intr[:2])*radius*(1+np.linalg.norm(p[:2])/p[2])/(p[2]-radius)
                    +getattr(f.intr,'projection_margin_px',0.)))+2
                x,y=np.rint(uv).astype(int); h,w=f.depth.shape
                if x-footprint<0 or y-footprint<0 or x+footprint>=w or y+footprint>=h: continue
                patch=f.depth[y-footprint:y+footprint+1,x-footprint:x+footprint+1]
                if np.isfinite(patch).all() and np.all(patch > p[2]+radius): covered[i]=True
        if not covered.all(): return False,'unknown_or_occluded_sweep',minimum
        return True,'observed_free_sweep',minimum
