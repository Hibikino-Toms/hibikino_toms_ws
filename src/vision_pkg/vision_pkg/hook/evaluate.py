"""Offline comparison and nonfabricated stage metrics."""
from pathlib import Path
import json
import time
import cv2
import numpy as np
from .data import load_frame, plain
from .pipeline import Pipeline


def evaluate(paths,cfg,output):
    out=Path(output);out.mkdir(parents=True,exist_ok=True)
    pipeline=Pipeline(cfg); records=[]; pipeline.click=(319.5,239.5)
    # Labels are optional and external to the algorithm. They are consulted
    # only below for scoring, never to select a branch in Pipeline.
    stages={m:dict(eligible=0,selected=0,correct=0,wrong_branch=0,held=0) for m in ('A','B','C')}
    for index,path in enumerate(paths):
        frame=load_frame(path)
        result,image=pipeline.process(frame,replay=True)
        truth=frame.metadata.get('ground_truth')
        result['source_record']=str(path)
        if truth is not None and result.get('selected_fruit_id') and result['methods']:
            # Map algorithm fruit to fixture owner through current detection.
            obs=next((o for o in result.get('fruits',[]) if o.get('id')==pipeline.selected),None)
            owner=frame.detections[obs['index']].get('fixture_object_id') if obs else None
            expected=next((g for g in truth if g['fruit_id']==owner),None)
            for method in ('A','B','C'):
                stage=stages[method]; stage['eligible']+=1
                branches=result['methods'].get(method,{}).get('candidates',[])
                if not branches: stage['held']+=1; continue
                stage['selected']+=1
                branch=branches[0]
                correct=(expected is not None and np.linalg.norm(np.asarray(branch['root_m'])-expected['calyx_m'])<.008
                         and abs(np.asarray(branch['axis'])@expected['axis'])>np.cos(np.radians(20)))
                stage['correct' if correct else 'wrong_branch']+=1
        records.append(plain(result))
        cv2.imwrite(str(out/f'overlay_{index:04d}.jpg'),image)
    with (out/'observations.jsonl').open('w') as stream:
        for r in records: stream.write(json.dumps(r,allow_nan=False)+'\n')
    summary=dict(records=len(records),input='saved_RGBD',simulated=all(r['simulated'] for r in records),
        comparison=stages,physical_insertion=dict(attempts=0,success_rate=None,contacts=None),
        engagement_rate=None,detachment_rate=None,robot_motion_time_sec=None,
        notes=['Oracle masks only if dataset says so; detector accuracy requires annotated real images.',
               'No hardware insertion, contact, engagement, detachment or movement was tested.'])
    for s in stages.values():
        s['correct_fraction']=s['correct']/s['selected'] if s['selected'] else None
        s['hold_fraction']=s['held']/s['eligible'] if s['eligible'] else None
    times=[r['timing_sec'].get('total',0) for r in records]
    summary['processing_sec']=dict(mean=float(np.mean(times)),max=float(np.max(times)))
    (out/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False))
    return summary
