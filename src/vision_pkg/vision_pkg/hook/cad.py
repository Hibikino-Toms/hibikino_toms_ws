"""Conservative surface-distance bounds against the actual supplied binary STL.

A positive distance to surfaces is NOT proof of free space inside an object.
These reports are offline CAD checks only, never motor authorization.
"""
from pathlib import Path
import struct
import numpy as np
from scipy.spatial import cKDTree


class MeshEnvelope:
    def __init__(self,path):
        path=Path(path)
        with path.open('rb') as stream:
            stream.read(80);n=struct.unpack('<I',stream.read(4))[0]
            dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])
            faces=np.fromfile(stream,dtype=dtype,count=n)
        if len(faces)!=n or path.stat().st_size!=84+n*50:raise ValueError('invalid binary STL')
        triangles=faces['vertices'].astype(float)*.001
        self.centres=triangles.mean(1)
        self.radii=np.linalg.norm(triangles-self.centres[:,None,:],axis=2).max(1)
        self.max_radius=float(self.radii.max());self.tree=cKDTree(self.centres)

    def lower_bound(self,point,radius=0.):
        distance,index=self.tree.query(point)
        bound=distance-self.radii[index]
        # Every triangle whose bounding sphere could improve this bound.
        candidates=self.tree.query_ball_point(point,max(0.,bound)+self.max_radius+1e-8)
        if candidates:
            ids=np.asarray(candidates)
            bound=float(np.min(np.linalg.norm(self.centres[ids]-point,axis=1)-self.radii[ids]))
        return float(bound-radius)

    def probe(self,matrix,camera,truth,cfg):
        inv=np.linalg.inv(matrix)
        def local(p):return np.asarray(p)@inv[:3,:3].T+inv[:3,3]
        report=dict(camera_surface_distance_lower_bound_m=self.lower_bound(local(camera)),
                    nominal_hook_probes=[],collision_certified=False,
                    reason='STL surface bound; nominal side rails only, unknown deployed body/closure remain pending')
        for branch in truth:
            axis=np.array(branch['axis']);root=np.array(branch['calyx_m'])
            contact=root+cfg['perception']['retained_distance_m']*axis
            direction=contact-camera;direction-=axis*(direction@axis)
            norm=np.linalg.norm(direction)
            if norm<1e-6:continue
            direction/=norm;right=np.cross(axis,direction);right/=np.linalg.norm(right)
            h=cfg['hook'];thickness=(h['outer_width_m']-h['opening_width_m'])/2
            offset=(h['outer_width_m']+h['opening_width_m'])/4
            points=[contact-direction*d+right*side*offset for d in np.linspace(0,h['insertion_m'],21) for side in (-1,1)]
            bound=min(self.lower_bound(local(p),thickness/2) for p in points)
            # Discrete path bound must also cover the half-sample gap.
            bound-=h['insertion_m']/40
            report['nominal_hook_probes'].append(dict(fruit_id=branch['fruit_id'],
                minimum_surface_clearance_lower_bound_m=bound,
                geometry_source='R1 labelled branch hypothesis, NOT perception output',
                status='collision_possible' if bound<=0 else 'surface_gap_only_not_free_space_certificate'))
        return report
