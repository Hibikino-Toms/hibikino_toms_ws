"""Dataset generation/evaluation and bounded camera-only recording."""
from pathlib import Path
import argparse
import json
import time
from .data import settings,save_frame,plain


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',default=None)
    sub=parser.add_subparsers(dest='command',required=True)
    fixture=sub.add_parser('fixture');fixture.add_argument('--model-folder',required=True);fixture.add_argument('--output',required=True)
    fixture.add_argument('--kind',choices=['isolated','r1'],default='r1');fixture.add_argument('--tilt-deg',type=float,default=45.)
    evaluation=sub.add_parser('evaluate');evaluation.add_argument('--dataset',required=True);evaluation.add_argument('--output',required=True)
    capture=sub.add_parser('capture');capture.add_argument('--output',required=True);capture.add_argument('--frames',type=int,default=10)
    trials=sub.add_parser('dense-trials',help='ordered read-only ablations on saved R1 and controlled dense scenes')
    trials.add_argument('--trial-root',required=True)
    trials.add_argument('--height-search',action='store_true',help='also test ideal heights 60/80/100mm; no hardware')
    trials.add_argument('--model-folder',default=None)
    args=parser.parse_args()
    if args.config is None:
        from ament_index_python.packages import get_package_share_directory
        args.config=str(Path(get_package_share_directory('vision_pkg'))/'config/hook_observation.yaml')
    cfg=settings(args.config)
    if args.command=='fixture':
        from .fixture import generate
        report,paths=generate(args.output,args.model_folder,args.kind,args.tilt_deg,cfg)
        print(json.dumps(dict(mesh=report,records=len(paths)),indent=2))
    elif args.command=='evaluate':
        from .evaluate import evaluate
        paths=sorted(p for p in Path(args.dataset).glob('*.json') if p.stem.isdigit())
        if not paths:raise ValueError('no numbered RGB-D records')
        print(json.dumps(evaluate(paths,cfg,args.output),indent=2))
    elif args.command=='dense-trials':
        from .dense_trials import challenge,comparison
        root=Path(args.trial_root);output=root/'dense_improvements';datasets={}
        for name in ('isolated','r1_0','r1_45'):
            paths=sorted((root/name).glob('[0-9]*.json'))
            if not paths:raise ValueError(f'{root/name}: generate baseline fixture first; see README')
            datasets[name]=paths
        for kind in ('fragmented','curved'):
            datasets['dense_'+kind]=challenge(output/('dense_'+kind),kind)
        report=comparison(datasets,cfg,output/'ablations')
        if args.height_search:
            if args.model_folder is None:raise ValueError('--height-search requires --model-folder')
            from .dense_trials import height_search
            print(json.dumps(height_search(root,cfg,args.model_folder),indent=2))
        print('Saved ordered ablation comparison to '+str(output/'ablations/comparison.json'))
    else:
        from .io import CameraSource
        if not 1<=args.frames<=1000:raise ValueError('--frames must be 1..1000')
        source=CameraSource(cfg,Path(args.config).resolve());index=0;deadline=time.monotonic()+60.
        try:
            while index<args.frames and time.monotonic()<deadline:
                try:frame=source.capture()
                except RuntimeError:continue
                if frame is None or time.time()-frame.stamp>.4:continue
                save_frame(args.output,index,frame);index+=1
            print(json.dumps(dict(saved=index,requested=args.frames,
                camera_only=True,pose_registered=False,actuator_interfaces=[])))
        finally:source.close()


if __name__=='__main__':main()
