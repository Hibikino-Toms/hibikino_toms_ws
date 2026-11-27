"""Labeled synthetic RGB-D from the supplied R1 component parameters.

These are oracle labels for algorithm tests, not model inference or hardware
success. STEP/STL surfaces and unmeasured hidden stems are not real ground truth.
"""
from pathlib import Path
import json
import struct
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from .data import Frame, save_frame


def mesh_summary(path):
    path=Path(path)
    with path.open('rb') as stream:
        stream.read(80); count=struct.unpack('<I',stream.read(4))[0]
        dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])
        faces=np.fromfile(stream,dtype=dtype,count=count)
    if len(faces)!=count or path.stat().st_size!=84+50*count:
        raise ValueError('expected binary STL')
    vertices=faces['vertices'].reshape(-1,3)
    return dict(file=str(path),triangles=count,bounds_mm=[vertices.min(0).tolist(),vertices.max(0).tolist()],
                role='reference envelope only; raycast uses labeled ellipsoid/tube approximation')


class Renderer:
    def __init__(self,origin,centre,width=640,height=480):
        forward=centre-origin; forward/=np.linalg.norm(forward)
        right=np.cross(forward,[0,0,1]); right/=np.linalg.norm(right)
        down=np.cross(forward,right)
        self.t=np.eye(4); self.t[:3,:3]=np.column_stack((right,down,forward)); self.t[:3,3]=origin
        self.intr=[435.,435.,319.5,239.5]
        y,x=np.indices((height,width)); self.rays=np.stack(((x-319.5)/435.,(y-239.5)/435.,np.ones_like(x)),axis=-1)
        self.depth=np.full((height,width),np.nan,np.float32)
        self.owner=np.zeros((height,width),np.int32)
        self.rgb=np.full((height,width,3),35,np.uint8)

    def ellipsoid(self,centre,radii,color,owner,rotation=None):
        rotation=np.eye(3) if rotation is None else rotation
        local_c=(np.asarray(centre)-self.t[:3,3])@self.t[:3,:3]
        if local_c[2]<=0: return
        r=float(max(radii)); f=self.intr[0]
        u,v=local_c[:2]/local_c[2]*f+np.array(self.intr[2:])
        px=int(np.ceil(f*r/max(.01,local_c[2]-r)))+3
        x0,x1=max(0,int(u)-px),min(self.rgb.shape[1],int(u)+px+1)
        y0,y1=max(0,int(v)-px),min(self.rgb.shape[0],int(v)+px+1)
        if x0>=x1 or y0>=y1:return
        world_rays=self.rays[y0:y1,x0:x1]@self.t[:3,:3].T
        rays=world_rays@rotation/np.asarray(radii)
        offset=(self.t[:3,3]-centre)@rotation/np.asarray(radii)
        a=np.sum(rays*rays,axis=-1); b=2*np.sum(rays*offset,axis=-1); c=offset@offset-1
        disc=b*b-4*a*c
        z=(-b-np.sqrt(np.maximum(0,disc)))/(2*a)
        old=self.depth[y0:y1,x0:x1]
        hit=(disc>=0)&(z>0)&(~np.isfinite(old)|(z<old))
        old[hit]=z[hit]; self.rgb[y0:y1,x0:x1][hit]=color; self.owner[y0:y1,x0:x1][hit]=owner

    def tube(self,points,diameters,color,owner):
        for a,b,da,db in zip(points[:-1],points[1:],diameters[:-1],diameters[1:]):
            n=max(2,int(np.ceil(np.linalg.norm(b-a)/.0007)))
            for t in np.linspace(0,1,n):
                self.ellipsoid(a*(1-t)+b*t,[float((da*(1-t)+db*t)/2)]*3,color,owner)

    def frame(self,stamp,metadata):
        detections=[]
        for ident in np.unique(self.owner):
            if ident==0:continue
            mask=self.owner==ident; y,x=np.nonzero(mask)
            if len(x)<10:continue
            name='tomato' if ident<100 else ('main-stem' if ident==100 else 'peduncle')
            detections.append(dict(class_name=name,confidence=1.,mask=mask,
                box=[int(x.min()),int(y.min()),int(x.max()+1),int(y.max()+1)],
                center=[float(x.mean()),float(y.mean())],center_source='oracle_mask',fixture_object_id=int(ident)))
        return Frame(self.rgb.copy(),self.depth.copy(),self.intr,self.t.copy(),stamp,detections,
                     'hook_map',0.,True,metadata)


def generate(output,model_folder,kind='r1',tilt_deg=45.,cfg=None):
    root=Path(model_folder)
    params=json.loads((root/'tomato_truss_R1_parameters.json').read_text(encoding='utf-8'))
    report=mesh_summary(root/'tomato_truss_R1.stl')
    from .cad import MeshEnvelope
    mesh=MeshEnvelope(root/'tomato_truss_R1.stl') if kind=='r1' and cfg is not None else None
    centers=np.array([f['center'] for f in params['fruits']])*.001
    offset=centers.mean(0)
    # Align CUT END -> fruit centroid with gravity/robot-side lean. Merely
    # turning the table model upside down would put the shared stem below it.
    cut_end=np.asarray(params['stems'][0]['points'][0])*.001
    model_up=cut_end-offset;model_up/=np.linalg.norm(model_up)
    model_right=np.array([1.,0,0])-model_up*model_up[0];model_right/=np.linalg.norm(model_right)
    model_forward=np.cross(model_up,model_right)
    tilt=np.radians(tilt_deg)
    world_up=np.array([0.,np.sin(tilt),np.cos(tilt)])
    world_right=np.array([1.,0,0]);world_forward=np.cross(world_up,world_right)
    rotation=np.column_stack((world_right,world_forward,world_up))@np.column_stack((model_right,model_forward,model_up)).T
    centre=np.array([0.,.45,.22])
    matrix=np.eye(4); matrix[:3,:3]=rotation; matrix[:3,3]=centre-rotation@offset
    def world(p):return (np.asarray(p)*.001-offset)@rotation.T+centre
    paths=[]
    angles=[0,-20,20,-40,40]
    if kind=='isolated': angles=[0,-20,20]
    for view,angle in enumerate(angles):
        height=(cfg['views']['height_offsets_m'][0] if cfg is not None else .08) if kind=='r1' else 0.
        distance=cfg['views']['distance_m'] if cfg is not None else .28
        horizontal=np.sqrt(distance**2-height**2)
        a=np.radians(angle); origin=centre+np.array([horizontal*np.sin(a),-horizontal*np.cos(a),height])
        renderer=Renderer(origin,centre)
        truth=[]
        if kind=='isolated':
            renderer.ellipsoid(centre,[.024]*3,(20,35,200),1)
            stem=np.array([centre+[0,0,.023],centre+[0,0,.065]])
            renderer.tube(stem,[.003,.003],(40,160,35),101)
            truth=[dict(fruit_id=1,branch_id=101,calyx_m=stem[0].tolist(),axis=[0,0,1])]
        else:
            for i,fruit in enumerate(params['fruits']):
                renderer.ellipsoid(world(fruit['center']),np.array(fruit['size'])*.0005,
                    (20,35,190),i+1,rotation)
            for i,stem in enumerate(params['stems']):
                owner=100+i
                renderer.tube(world(stem['points']),np.array(stem['diameters'])*.001,(40,155,35),owner)
                if i:
                    fruit_id=int(stem['id'].split('T')[-1])
                    # Parameter tube runs from common axis toward fruit.
                    points=world(stem['points'])
                    truth.append(dict(fruit_id=fruit_id,branch_id=owner,calyx_m=points[-1].tolist(),
                                      points_m=points[::-1].tolist(),
                                      axis=((points[-2]-points[-1])/np.linalg.norm(points[-2]-points[-1])).tolist()))
            # Calyx leaves intentionally create branches/ambiguity; no artificial
            # assumption that every green segment is a stem.
            for i,fruit in enumerate(params['fruits']):
                c=world(fruit['calyx_center'])
                for theta in np.linspace(0,2*np.pi,6)[:-1]:
                    r=Rotation.from_euler('z',theta).as_matrix()@rotation
                    renderer.ellipsoid(c+r[:,0]*.004,[.006,.0015,.001],(40,160,35),200+i,r)
        metadata=dict(dataset='synthetic_oracle_'+kind,view=angle,table_to_map=matrix.tolist(),
            tilt_from_vertical_deg=tilt_deg,ground_truth=truth,mesh=report,
            hanging_reference='cut_end_to_mean_fruit_centre',height_above_centre_m=height,
            ideal_pitch_deg=float(np.degrees(np.arcsin(height/distance))),
            physical_view_executable=False,
            hidden_stems='estimated CAD geometry, not physical annotations',
            model_inference=False,calibration_source='virtual_camera_exact')
        if mesh is not None:
            metadata['cad_check']=mesh.probe(matrix,origin,truth,cfg)
        # Repeat stationary views: a moving camera frame cannot be fused as a
        # stopped exposure. Timestamp in simulated dataset clock, not wall time.
        for repeat in range(5):
            frame=renderer.frame(100.+view+repeat*.1,metadata)
            # Calyx owners are green evidence only; not a main-stem class.
            frame.detections=[d for d in frame.detections if d['fixture_object_id']<200]
            paths.append(save_frame(output,len(paths),frame))
    return report,paths
