"""Read-only regression tests: labels are only synthetic oracle masks."""
from copy import deepcopy
from pathlib import Path
import tempfile
import unittest
import json
import numpy as np
import yaml
from vision_pkg.hook.data import Frame,settings,save_frame,load_frame
from vision_pkg.hook.fixture import Renderer
from vision_pkg.hook.perception import analyse,fruit_observations
from vision_pkg.hook.pipeline import Pipeline
from vision_pkg.hook.mapping import Evidence,FruitMap
from vision_pkg.hook.planning import candidates,missing_calibration,view_plan

CONFIG=Path(__file__).parents[1]/'config/hook_observation.yaml'


def isolated():
    centre=np.array([0.,.45,.22]);r=Renderer(np.array([0.,.17,.22]),centre)
    r.ellipsoid(centre,[.024]*3,(20,35,200),1)
    r.tube(np.array([centre+[0,0,.023],centre+[0,0,.065]]),[.003,.003],(40,160,35),101)
    return r.frame(100.,dict(registered_pose=True))


class HookTests(unittest.TestCase):
    def setUp(self):self.cfg=settings(CONFIG);self.frame=isolated()

    def observation(self,f=None):
        f=f or self.frame
        return next(o for o in fruit_observations(f) if o.get('point') is not None)

    def test_independent_dimensions(self):
        h=self.cfg['hook'];self.assertEqual(h['opening_width_m'],.020)
        self.assertEqual(h['outer_width_m'],.027);self.assertEqual(h['claw_thickness_m'],.004)
        self.assertEqual(h['capture_width_m'],.017);self.assertEqual(h['capture_depth_m'],.020)
        h['opening_width_m']=.019;self.assertEqual(h['insertion_m'],.020)

    def test_bad_geometry(self):
        self.cfg['hook']['insertion_m']=float('nan')
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'bad.yaml';path.write_text(yaml.safe_dump(self.cfg))
            with self.assertRaises(ValueError):settings(path)

    def test_bad_transform(self):
        self.frame.t_map_camera[0,0]=2
        with self.assertRaises(ValueError):self.frame.validate()

    def test_dataset_roundtrip(self):
        with tempfile.TemporaryDirectory() as tmp:
            copy=load_frame(save_frame(tmp,0,self.frame))
            np.testing.assert_allclose(copy.depth,self.frame.depth,equal_nan=True)
            np.testing.assert_allclose(copy.t_map_camera,self.frame.t_map_camera)
            self.assertTrue(np.array_equal(copy.detections[0]['mask'],self.frame.detections[0]['mask']))

    def test_single_stem_B_and_C_without_detector_stem(self):
        f=self.frame;f.detections=[d for d in f.detections if d['class_name']=='tomato']
        result=analyse(f,self.observation(),self.cfg)
        self.assertEqual(len(result['methods']['B']['candidates']),1)
        self.assertEqual(len(result['methods']['C']['candidates']),1)
        self.assertFalse(result['methods']['A']['candidates'])
        p=result['methods']['B']['candidates'][0]
        self.assertLess(p['fruit_attachment_surface_gap_m'],.007)
        self.assertAlmostEqual(p['retained_distance_m'],.0075)

    def test_depth_missing_holds(self):
        f=self.frame;f.depth[:]=np.nan
        self.assertFalse(any(o.get('point') is not None for o in fruit_observations(f)))

    def test_background_branch_not_assumed_attachment(self):
        f=self.frame;green=f.rgb[:,:,1]>100;f.depth[green]+=.10
        result=analyse(f,self.observation(),self.cfg)
        self.assertFalse(result['methods']['B']['candidates'])
        self.assertIn('green_overlap_not_attached_to_target_in_3D',[p['reason'] for p in result['rejected']])

    def test_main_stem_veto(self):
        f=self.frame;stem=next(d for d in f.detections if d['class_name']=='peduncle')
        stem['class_name']='main-stem'
        self.assertFalse(analyse(f,self.observation(),self.cfg)['methods']['B']['candidates'])

    def test_bbox_only_not_branch(self):
        f=self.frame;next(d for d in f.detections if d['class_name']=='tomato')['mask']=None
        self.assertFalse(any(o.get('point') is not None for o in fruit_observations(f)))

    def test_sweep_unknown_never_free(self):
        evidence=Evidence(self.cfg);evidence.add(self.frame)
        clear,reason,_=evidence.free(np.array([[0.,.43,.35]]),.003)
        self.assertFalse(clear)
        self.assertIn(reason,('unknown_or_occluded_sweep','occupied_sweep'))

    def test_occupied_is_not_free(self):
        evidence=Evidence(self.cfg);evidence.add(self.frame)
        clear,_,_=evidence.free(evidence.cloud[:1],.003);self.assertFalse(clear)

    def test_capture_not_proven_from_aperture(self):
        result=analyse(self.frame,self.observation(),self.cfg)
        branch=result['methods']['B']['candidates'][0];branch['fruit_id']=1
        evidence=Evidence(self.cfg);evidence.add(self.frame)
        c=candidates(branch,self.frame,self.cfg,evidence,2)[0]
        self.assertFalse(c['capture_proven']);self.assertFalse(c['motion_permitted'])
        np.testing.assert_allclose(c['insertion_direction'],-c['pull_direction'])
        self.assertAlmostEqual(np.linalg.norm(np.array(c['end_pose']['position_m'])-c['start_pose']['position_m']),.020)
        self.assertIsNone(c['checks']['pull']['clear'])

    def test_unmeasured_hand_eye_and_pitch(self):
        self.assertIn('j3_to_camera_matrix',missing_calibration(self.cfg))
        plans=view_plan(np.array([0.,.45,.22]),self.frame,self.cfg)
        self.assertTrue(all(not p['executable'] for p in plans))
        self.assertTrue(all('requires_unavailable_pitch' in p['reasons'] for p in plans))

    def test_stale_and_duplicate_hold(self):
        pipe=Pipeline(self.cfg)
        result,_=pipe.process(self.frame,now=101.)
        self.assertIn('stale_or_future_image',result['reason'])
        pipe.process(self.frame,replay=True)
        result,_=pipe.process(self.frame,replay=True)
        self.assertIn('duplicate_or_out_of_order_frame',result['reason'])

    def test_capture_pose_time_gap(self):
        self.frame.pose_gap_sec=.2
        result,_=Pipeline(self.cfg).process(self.frame,replay=True)
        self.assertIn('capture_TF_time_mismatch',result['reason'])

    def test_locked_fruit_is_not_neighbour(self):
        pipe=Pipeline(self.cfg);pipe.select(319,239)
        for i in range(5):
            self.frame.stamp=100.+i*.1;result,_=pipe.process(self.frame,replay=True)
        self.assertIsNotNone(pipe.selected)
        self.frame.detections=[];self.frame.stamp+=.1
        result,_=pipe.process(self.frame,replay=True)
        self.assertIn('locked_fruit_lost_or_ambiguous_no_neighbour_switch',result['reason'])
        self.assertIsNotNone(pipe.selected)

    def test_ambiguous_3D_identity_not_relabelled(self):
        mapping=FruitMap(self.cfg['tracking'])
        mapping.update([dict(point=np.array([-.003,0,0])),dict(point=np.array([.003,0,0]))],1.)
        observations=mapping.update([dict(point=np.array([0.,0,0]))],1.1)
        self.assertEqual(observations[0]['association'],'ambiguous')
        self.assertNotIn('id',observations[0])

    def test_multiple_frames_same_view_not_multiview(self):
        e=Evidence(self.cfg);p=analyse(self.frame,self.observation(),self.cfg)['methods']['B']['candidates'][0]
        self.assertEqual(e.supports(1,p,self.frame),1)
        self.frame.stamp+=.1;self.assertEqual(e.supports(1,p,self.frame),1)

    def test_independent_views_confirm_same_world_branch(self):
        evidence=Evidence(self.cfg)
        branch=analyse(self.frame,self.observation(),self.cfg)['methods']['B']['candidates'][0]
        self.assertEqual(evidence.supports(1,branch,self.frame),1)
        second=deepcopy(self.frame);second.stamp+=1.
        second.t_map_camera[:3,3]+=[.1,.02,0.]
        self.assertEqual(evidence.supports(1,branch,second),2)

    def test_motion_invalidates_old_cloud_evidence(self):
        mapping=FruitMap(self.cfg['tracking'])
        mapping.update([dict(point=np.array([0.,0,0]))],1.)
        mapping.update([dict(point=np.array([.02,0,0]))],1.1)
        self.assertEqual(mapping.revision,1)

    def test_stop_preview_and_resume_separate(self):
        p=Pipeline(self.cfg);p.paused=True
        result,_=p.process(self.frame,replay=True)
        self.assertIn('operator_stop',result['reason'])
        self.assertFalse(p.preview_insertion(result))

    def test_readonly_node_has_no_actuator_API(self):
        source=(Path(__file__).parents[1]/'vision_pkg/hook/node.py').read_text()
        self.assertNotIn('create_client(',source)
        self.assertNotIn('serial.Serial(',source)
        self.assertNotIn('world_goal',source)


if __name__=='__main__':unittest.main()
