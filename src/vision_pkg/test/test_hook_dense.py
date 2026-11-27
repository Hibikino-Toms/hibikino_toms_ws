"""Observed-edge fusion, active-view choices, local tangents and hold gates."""
from copy import deepcopy
from pathlib import Path
import tempfile
import unittest
import numpy as np
from scipy.spatial import cKDTree
from vision_pkg.hook.data import settings,load_frame
from vision_pkg.hook.dense_trials import challenge,run
from vision_pkg.hook.fragments import BranchFusion
from vision_pkg.hook.perception import fit_branch
from vision_pkg.hook.planning import rank_views
from vision_pkg.hook.pipeline import Pipeline
from vision_pkg.hook.mapping import Evidence

CONFIG=Path(__file__).parents[1]/'config/hook_observation.yaml'


class DenseTests(unittest.TestCase):
    def setUp(self):self.cfg=settings(CONFIG)

    def test_observed_partial_views_recover_dense_branch_without_labels(self):
        with tempfile.TemporaryDirectory() as tmp:
            paths=challenge(Path(tmp)/'input','fragmented')
            # Remove labels before the actual pipeline processes any image.
            frames=[load_frame(p) for p in paths];pipe=Pipeline(self.cfg);pipe.select(319,239)
            found=[]
            for f in frames:
                f.metadata.pop('ground_truth',None)
                for d in f.detections:d.pop('fixture_object_id',None)
                r,_=pipe.process(f,replay=True);found.extend(r['methods'].get('C',{}).get('candidates',[]))
            self.assertTrue(found)
            self.assertTrue(any(b.get('fused') and b['independent_views']>=2 for b in found))
            self.assertFalse(r['motion_permitted'])

    def records(self,gap=False,same_view=False,foreign=False):
        x=np.arange(0,.031,.00075)
        records=[]
        for i in range(2):
            pts=np.c_[np.zeros(len(x)),np.full(len(x),.45),.243+x]
            if foreign and i:pts[:,0]+=.025
            parts=[np.arange(len(x))]
            if gap:parts=[np.flatnonzero(x<.012),np.flatnonzero(x>.021)]
            fragments=[]
            for ids in parts:
                pp=pts[ids]
                fragments.append(dict(points_m=pp,root_flags=x[ids]<.003,
                    widths_m=np.full(len(ids),.003),pixels=np.zeros((len(ids),2),int)))
            records.append(dict(stamp=100.+i,fruit_id=1,fragments=fragments,
                camera=np.array([0. if same_view else .1*i,.17,.22])))
        return records

    def sample_frame(self,tmp):return load_frame(challenge(tmp,'fragmented')[0])

    def test_unobserved_gap_is_never_bridged(self):
        with tempfile.TemporaryDirectory() as tmp:
            fusion=BranchFusion(self.cfg);fusion.records=self.records(gap=True)
            branches,_=fusion.resolve(self.sample_frame(tmp));self.assertFalse(branches)

    def test_same_view_cannot_confirm_fragment_attachment(self):
        with tempfile.TemporaryDirectory() as tmp:
            fusion=BranchFusion(self.cfg);fusion.records=self.records(same_view=True)
            branches,_=fusion.resolve(self.sample_frame(tmp));self.assertFalse(branches)

    def test_parallel_foreign_branch_not_merged(self):
        with tempfile.TemporaryDirectory() as tmp:
            fusion=BranchFusion(self.cfg);fusion.records=self.records(foreign=True)
            branches,_=fusion.resolve(self.sample_frame(tmp));self.assertFalse(branches)

    def test_two_supported_root_connections_stay_ambiguous(self):
        with tempfile.TemporaryDirectory() as tmp:
            records=self.records()
            for rec in records:
                extra=deepcopy(rec['fragments'][0]);extra['points_m'][:,0]+=.016
                rec['fragments'].append(extra)
            fusion=BranchFusion(self.cfg);fusion.records=records
            branches,d=fusion.resolve(self.sample_frame(tmp))
            self.assertFalse(branches);self.assertEqual(d['reason'],'ambiguous_multiview_calyx_connections')

    def test_node_budget_holds_instead_of_truncating_branch(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.cfg['perception']['fragment_max_nodes']=3
            fusion=BranchFusion(self.cfg);fusion.records=self.records()
            branches,d=fusion.resolve(self.sample_frame(tmp))
            self.assertFalse(branches);self.assertEqual(d['reason'],'fragment_node_budget_exceeded')

    def test_curved_branch_contact_uses_local_tangent(self):
        theta=np.linspace(0,1.4,90);radius=.028
        points=np.c_[radius*(1-np.cos(theta)),np.zeros(len(theta)),radius*np.sin(theta)]
        curved=fit_branch(points,None,self.cfg['perception'])
        self.assertEqual(curved['reason'],'branch_hypothesis')
        tangent=np.array([np.sin(.0075/radius),0,np.cos(.0075/radius)])
        angle=np.degrees(np.arccos(np.clip(abs(curved['axis']@tangent),0,1)))
        self.assertLess(angle,3.)
        old=deepcopy(self.cfg['perception']);old['curve_enabled']=False
        global_fit=fit_branch(points,None,old)
        if global_fit['reason']=='branch_hypothesis':
            old_angle=np.degrees(np.arccos(np.clip(abs(global_fit['axis']@tangent),0,1)))
            self.assertGreater(old_angle,20.)

    def test_sharp_corner_not_smoothed_into_valid_curve(self):
        a=np.c_[np.zeros(15),np.zeros(15),np.linspace(0,.014,15)]
        b=np.c_[np.linspace(.001,.02,20),np.zeros(20),np.full(20,.014)]
        result=fit_branch(np.r_[a,b],None,self.cfg['perception'])
        self.assertNotEqual(result['reason'],'branch_hypothesis')

    def test_active_view_ranks_known_occluder_but_keeps_unknown(self):
        evidence=Evidence(self.cfg)
        evidence.cloud=np.array([[0,-.06,0],[0,-.058,0],[0,-.062,0]])
        evidence.tree=cKDTree(evidence.cloud)
        choices=[dict(azimuth_deg=0,height_above_centre_m=.08,pose=dict(position_m=[0,-.12,0])),
                 dict(azimuth_deg=20,height_above_centre_m=.08,pose=dict(position_m=[.1,-.1,0]))]
        ordered=rank_views(choices,[[0,0,0]],evidence,self.cfg)
        self.assertEqual(ordered[0]['azimuth_deg'],20)
        self.assertTrue(ordered[0]['visibility_prediction']['unobserved_rays_remain_unknown'])

    def test_target_change_and_pause_prevent_old_fragment_use(self):
        p=Pipeline(self.cfg);p.fragments.records=self.records();p.select(10,10)
        self.assertFalse(p.fragments.records);p.paused=True
        with tempfile.TemporaryDirectory() as tmp:
            r,_=p.process(self.sample_frame(tmp),replay=True)
            self.assertIn('operator_stop',r['reason']);self.assertFalse(r['candidates'])

    def test_measured_translation_is_not_a_complete_handeye(self):
        np.testing.assert_allclose(self.cfg['calibration']['j3_to_camera_translation_m'],[0,0,.12])
        self.assertIsNone(self.cfg['calibration']['j3_to_camera_matrix'])
        self.assertFalse(self.cfg['calibration']['hand_eye_verified'])
        self.assertAlmostEqual(self.cfg['calibration']['roll_radians_per_count']*1350,np.pi/2)


if __name__=='__main__':unittest.main()
