"""Reproducible ordered ablations on saved RGB-D and controlled dense scenes.

Ground truth is scoring-only. Camera-pose choices use graph evidence and
already-observed surfaces, never future RGB, masks, depths or fixture labels.
"""
from copy import deepcopy
from pathlib import Path
import json
import time
import cv2
import numpy as np
from vision_pkg.cutting.geometry import transform
from .data import load_frame, save_frame, plain
from .fixture import Renderer
from .pipeline import Pipeline
from .planning import rank_views


def scoring_truth(frame,owner):
    """External fixture annotation lookup AFTER inference, never used by it.

    Older R1 captures only stored the first-segment axis, which is not the
    tangent 7.5mm along a curved branch. Restore its full CAD-parameter polyline
    for scoring, with explicit provenance, without editing captured inputs.
    """
    expected=next((dict(g) for g in frame.metadata.get('ground_truth',[]) if g['fruit_id']==owner),None)
    if expected is None:return None
    if 'points_m' not in expected and frame.metadata.get('dataset')=='synthetic_oracle_r1':
        params=Path(frame.metadata['mesh']['file']).parent/'tomato_truss_R1_parameters.json'
        if params.exists():
            stems=json.loads(params.read_text())['stems']
            stem=next((s for s in stems if s['id']==f'S_T{owner}'),None)
            if stem is not None:
                expected['points_m']=transform(np.array(frame.metadata['table_to_map']),
                    np.array(stem['points'])[::-1]*.001).tolist()
                expected['scoring_annotation_source']=str(params)
    return expected


def challenge(folder,kind):
    """Three touching fruits plus known missing depths or a curved pedicel.

    Deliberate depth holes are identified as such in metadata; they emulate
    missing thin-stem support, not sensor/model performance on real plants.
    """
    paths=[];centre=np.array([0.,.45,.22]);root=centre+[0,0,.023]
    if kind=='curved':
        theta=np.linspace(0,1.4,90);r=.028
        stem=root+np.c_[r*(1-np.cos(theta)),np.zeros(len(theta)),r*np.sin(theta)]
    else:stem=np.array([root,root+[0,0,.038]])
    for view,angle in enumerate([0,-20,20]):
        a=np.radians(angle);origin=centre+np.array([.28*np.sin(a),-.28*np.cos(a),0.])
        renderer=Renderer(origin,centre)
        for ident,shift in enumerate(([0,0,0],[-.046,0,-.002],[.046,0,-.002]),1):
            renderer.ellipsoid(centre+shift,[.024]*3,(20,35,200),ident)
        renderer.tube(stem,np.full(len(stem),.003),(40,160,35),101)
        if kind=='fragmented':
            mask=renderer.owner==101;yy,xx=np.nonzero(mask)
            local=renderer.rays[yy,xx]*renderer.depth[yy,xx,None]
            world=transform(renderer.t,local);height=world[:,2]-root[2]
            # Neither individual image contains a continuous >=16mm branch;
            # overlap across independent views supports the full measured path.
            if view==0:missing=(height>.013)&(height<.021)
            else:missing=((height>.009)&(height<.011))|(height>.024)
            renderer.depth[yy[missing],xx[missing]]=np.nan
        axis=stem[1]-stem[0];axis/=np.linalg.norm(axis)
        metadata=dict(dataset='controlled_dense_'+kind,registered_pose=True,view=angle,
            ground_truth=[dict(fruit_id=1,branch_id=101,calyx_m=root.tolist(),axis=axis.tolist(),
                               points_m=stem.tolist())],
            controlled_depth_dropout=kind=='fragmented',model_inference=False,
            description='3 touching fruits, ideal virtual camera, oracle masks; NOT R1 performance')
        for repeat in range(5):paths.append(save_frame(folder,len(paths),renderer.frame(100+view+repeat*.1,metadata)))
    return paths


def run(paths,cfg,output,active=False,click=(319.5,239.5)):
    out=Path(output);out.mkdir(parents=True,exist_ok=True)
    # Only generated outputs in this run's own directories. Shorter active
    # runs must not leave old trailing exposures to be replayed accidentally.
    for old in out.glob('overlay_[0-9]*.jpg'):old.unlink()
    for suffix in ('json','png','npz'):
        for old in (out/'replay').glob('[0-9]*.'+suffix):old.unlink()
    frames=[load_frame(p) for p in paths]
    groups=[]
    for f in frames:
        if not groups or np.linalg.norm(groups[-1][-1].t_map_camera[:3,3]-f.t_map_camera[:3,3])>.003:groups.append([])
        groups[-1].append(f)
    pipe=Pipeline(cfg);pipe.select(*click)
    pending=list(range(len(groups)));order=[];rows=[];timings=[];summary=dict(eligible=0,selected=0,correct=0,wrong_branch=0,held=0)
    summary.update(wrong_local_axis=0,wrong_contact=0)
    next_group=0;clock=100.;last=None;started=time.perf_counter()
    while pending:
        group=groups[next_group];pending.remove(next_group);order.append(next_group)
        for fi,f in enumerate(group):
            original_stamp=f.stamp;f.stamp=clock;clock+=.1
            # Exact acquired order can be replayed by the ordinary ROS launch.
            # Save inputs, not the post-inference scoring annotations.
            save_frame(out/'replay',len(rows),f)
            result,image=pipe.process(f,replay=True);result['source_stamp']=original_stamp
            result['source_view']=f.metadata.get('view');last=result
            obs=next((o for o in result.get('fruits',[]) if o.get('id')==pipe.selected),None)
            expected=None
            if obs is not None:
                # Labels enter only scoring, after Pipeline returns.
                owner=f.detections[obs['index']].get('fixture_object_id')
                expected=scoring_truth(f,owner)
            branches=result.get('methods',{}).get('C',{}).get('candidates',[])
            if result.get('methods') and expected:
                summary['eligible']+=1
                if branches:
                    summary['selected']+=1;b=branches[0]
                    axis=np.asarray(expected['axis']);contact_expected=np.asarray(expected['calyx_m'])+axis*cfg['perception']['retained_distance_m']
                    if expected.get('points_m') is not None:
                        points=np.array(expected['points_m']);d=np.r_[0,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
                        s=cfg['perception']['retained_distance_m'];contact_expected=np.array([np.interp(s,d,points[:,j]) for j in range(3)])
                        k=min(max(1,int(np.searchsorted(d,s))),len(points)-1);axis=points[k]-points[k-1];axis/=np.linalg.norm(axis)
                    root_error=float(np.linalg.norm(b['root_m']-expected['calyx_m']))
                    contact_error=float(np.linalg.norm(b['contact_m']-contact_expected))
                    axis_error=float(np.degrees(np.arccos(np.clip(abs(b['axis']@axis),0,1))))
                    summary['wrong_branch']+=int(root_error>=.008)
                    summary['wrong_contact']+=int(contact_error>=.008)
                    summary['wrong_local_axis']+=int(axis_error>=20)
                    correct=root_error<.008 and contact_error<.008 and axis_error<20
                    summary['correct']+=int(correct)
                    result['scoring_only']=dict(root_error_m=root_error,contact_error_m=contact_error,
                        local_axis_error_deg=axis_error,ground_truth_not_available_to_pipeline=True,
                        annotation_source=expected.get('scoring_annotation_source','saved_fixture_polyline'))
                else:summary['held']+=1
            rows.append(plain(result));timings.append(result['timing_sec']['total'])
            cv2.imwrite(str(out/f'overlay_{len(rows)-1:04d}.jpg'),image)
        # In a closed-loop fixture replay stop when the observer asks to review.
        if active and last.get('observation_action') in ('STOP_OBSERVING_REVIEW_CANDIDATE',
                'HOLD_REOBSERVATION_LIMIT_OR_COVERAGE_REACHED'):break
        if not pending:break
        if active:
            interest=[]
            for record in pipe.fragments.records:
                for frag in record['fragments']:
                    interest.extend(frag['points_m'][frag['root_flags']]);interest.extend(frag['points_m'][[0,-1]])
            choices=[]
            for i in pending:
                # Candidate extrinsics are known camera commands in simulation.
                # NO future image/depth/owner is inspected to make this choice.
                f=groups[i][0]
                choices.append(dict(pool_index=i,pose=dict(position_m=f.t_map_camera[:3,3]),
                    azimuth_deg=f.metadata.get('view',0),height_above_centre_m=f.metadata.get('height_above_centre_m',0)))
            ranked=rank_views(choices,interest,pipe.evidence,cfg) if interest else choices
            next_group=ranked[0]['pool_index']
        else:next_group=pending[0]
    summary.update(views_acquired=len(order),view_order=order,records=len(rows),
        processing_sec=dict(mean=float(np.mean(timings)),max=float(np.max(timings)),total_wall=time.perf_counter()-started),
        motion_permitted=False,physical_attempts=0,ground_truth_used_for_selection=False,
        hold_fraction=summary['held']/summary['eligible'] if summary['eligible'] else None)
    with (out/'observations.jsonl').open('w') as stream:
        for row in rows:stream.write(json.dumps(row,allow_nan=False)+'\n')
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    return summary


def comparison(datasets,cfg,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=True);report={}
    for stage in ('baseline','step2_fragments','step3_active_views','step4_curves'):
        variant=deepcopy(cfg)
        variant['perception']['fragment_fusion_enabled']=stage!='baseline'
        variant['perception']['curve_enabled']=stage=='step4_curves'
        variant['views']['active_selection_enabled']=stage in ('step3_active_views','step4_curves')
        report[stage]={}
        for name,paths in datasets.items():
            result=run(paths,variant,output/stage/name,active=variant['views']['active_selection_enabled'])
            report[stage][name]=result
        print(stage,{k:{field:v[field] for field in ('selected','correct','wrong_branch','held','views_acquired')} for k,v in report[stage].items()},flush=True)
    (output/'comparison.json').write_text(json.dumps(report,indent=2))
    return report


def height_search(root,cfg,model_folder):
    """Additional ideal-view test, not an executable pitch-free robot motion."""
    from .fixture import generate
    root=Path(root);output=root/'dense_improvements';report={}
    for tilt in (0,45):
        paths=sorted((root/f'r1_{tilt}').glob('[0-9]*.json'))
        for height in (.060,.100):
            variant=deepcopy(cfg);variant['views']['height_offsets_m']=[height]
            folder=output/f'r1_{tilt}_height{int(height*1000)}'
            if len(list(folder.glob('[0-9]*.json')))!=25:
                generate(folder,model_folder,tilt_deg=tilt,cfg=variant)
            paths+=sorted(folder.glob('[0-9]*.json'))
        report[str(tilt)]=run(paths,cfg,output/f'r1_{tilt}_height_search',active=True)
    (output/'height_comparison.json').write_text(json.dumps(report,indent=2))
    return report
