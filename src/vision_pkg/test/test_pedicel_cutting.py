"""Offline fixtures only: no camera/USB/motor connection."""
from copy import deepcopy
from pathlib import Path
import numpy as np
import pytest
import yaml
import cv2
import json
from vision_pkg.cutting.config import validate, UniqueLoader
from vision_pkg.cutting.geometry import Calibration, sphere_clear
from vision_pkg.cutting.perception import FruitLock, branch_path, metric_branch, TemporalCandidate
from vision_pkg.cutting.scene import CutScene
from vision_pkg.cutting.simulation import SyntheticCluster

ROOT = Path(__file__).resolve().parents[1]


def config():
    root = yaml.safe_load((ROOT/'config/vision_xy_tracking.yaml').read_text())
    extra = yaml.safe_load((ROOT/'config/pedicel_cutting.yaml').read_text())
    root['cutting'] = deepcopy(extra['cutting'])
    root['cutting']['calibration'].update(extra['simulation_calibration'])
    root['cutting']['calibration']['camera_to_opening_optical_m'] = [0., 0., .15]
    return root


def observe(scene, renderer, pose, ee, n, count=5):
    image, depth, ds, stamp = renderer.frame(pose, [600, 600, 320, 240], 1+n*.07, 640, 480, count=count)
    selected = scene.select(ds, stamp)
    return scene.evaluate(ds, selected, depth*.0001, [600, 600, 320, 240], pose, stamp, ee, True), ds, depth


@pytest.mark.parametrize('count', [1, 5])
def test_closed_loop_fixed_world_converges_to_opening(count):
    root = config()
    scene, renderer = CutScene(root), SyntheticCluster(root)
    pose, ee = [.1, .25, .1, np.pi/2], {'pot1': 1900, 'enc4': 0}
    scene.lock.click = (320, 240)
    actions = []
    for n in range(100):
        out, _, _ = observe(scene, renderer, pose, ee, n, count)
        json.dumps(out, allow_nan=False)
        action = out.get('action')
        if action is None:
            continue
        actions.append(action['kind'])
        if action['kind'] in ('xy', 'z'):
            assert np.linalg.norm(np.asarray(action['pose'][:3])-pose[:3]) <= .003001
            assert action['pose'][3] == pose[3]
            pose = action['pose']
        elif action['kind'] == 'rail':
            assert -10 <= action['target'] < ee['enc4']
            ee['enc4'] = action['target']
        else:
            assert action['kind'] == 'close'
            assert 'rail' in actions and 'xy' in actions and 'z' in actions
            assert np.linalg.norm(out['error_camera_m']) < .003
            return
    pytest.fail(out['reason'])


def test_no_nearest_fruit_switch_after_loss():
    root = config()
    renderer = SyntheticCluster(root)
    _, _, ds, _ = renderer.frame([0,0,.1,np.pi/2], [600,600,320,240],1,640,480)
    lock = FruitLock(root['cutting']['perception'])
    lock.click = (320,240)
    assert lock.select(ds, 1) is ds[0]
    ident = lock.ident
    assert lock.select(ds[1:], 100) is None
    assert lock.ident == ident
    assert lock.select(ds, 101) is ds[0]


def test_common_axis_and_multiple_attachments_are_rejected():
    cfg = config()['cutting']['perception']
    fruit = np.zeros((100,100), np.uint8)
    cv2.circle(fruit, (50,70), 15,1,-1)
    stem = np.zeros_like(fruit)
    cv2.line(stem,(45,54),(45,10),1,3)
    cv2.line(stem,(55,54),(55,10),1,3)
    path, reason = branch_path(stem>0, [fruit>0], fruit>0, np.zeros_like(fruit,bool), cfg)
    assert path is None and reason == 'attachment_hidden_or_multiple'


def test_unknown_depth_and_obstacles_are_not_free():
    depth = np.ones((100,100))
    intr = [100,100,50,50]
    assert sphere_clear(depth,intr,[0,0,.2],.01)[0]
    depth[50,50] = 0
    assert not sphere_clear(depth,intr,[0,0,.2],.01)[0]
    depth[50,50] = .1
    assert not sphere_clear(depth,intr,[0,0,.2],.01)[0]
    assert not sphere_clear(depth,intr,[0,.5,.2],.01)[0]


def test_confirmed_hardware_offset_is_out_of_view_for_short_entry():
    extra = yaml.safe_load((ROOT/'config/pedicel_cutting.yaml').read_text())
    cal = Calibration(extra['cutting']['calibration'])
    assert cal.extension(-50) == pytest.approx(.12)
    assert cal.encoder(.012) == -5
    assert not sphere_clear(np.ones((480,640)), [434.736,433.72,326.62,241.29],
        cal.offset+cal.axis*.024, .004)[0]
    with pytest.raises(ValueError, match='CALIBRATION_REQUIRED'):
        cal.require_motion()


def test_duplicate_and_jumping_observations_cannot_authorize_cut():
    gate = TemporalCandidate(3,.003)
    c = {'point_base':[0,0,.1]}
    assert not gate.update(c,1,('epoch',1))
    assert not gate.update(c,1,('epoch',1))
    assert not gate.update(c,2,('epoch',1))
    assert gate.update(c,3,('epoch',1))
    assert not gate.update({'point_base':[.03,0,.1]},4,('epoch',1))
    assert not gate.update(c,5,('different_epoch',1))


def test_no_depth_fallback_from_fruit_or_background():
    root = config(); scene = CutScene(root); renderer = SyntheticCluster(root)
    scene.lock.click = (320,240)
    _, _, ds, stamp = renderer.frame([0,0,.1,np.pi/2],[600,600,320,240],1,640,480,count=1)
    selected = scene.select(ds,stamp)
    depth = np.ones((480,640))*.15
    depth[ds[1]['mask']] = 0
    out = scene.evaluate(ds,selected,depth,[600,600,320,240],[0,0,.1,np.pi/2],stamp,{'pot1':1900,'enc4':0},True)
    assert out['action'] is None and 'depth' in out['reason']


def test_mask_disappearance_is_not_severance_evidence():
    scene = CutScene(config())
    scene.intent = {'phase':'VERIFY'}
    scene.authorized = dict(point=np.array([0,0,.1]), tangent=np.array([0,1,0]), target_id=1, stamp=0)
    scene.lock.ident = 1
    out = {}
    for _ in range(10):
        scene._verify(out,np.zeros((100,100),bool),np.zeros((100,100),bool),np.ones((100,100)),
                      [100,100,50,50],[0,0,0,np.pi/2])
    assert out.get('pedicel_severed') is not True


@pytest.mark.parametrize('section,key,value', [
    ('motion','max_insertion_m',.121), ('motion','rail_pwm',256),
    ('motion','rail_tolerance_counts',4), ('motion','max_alignment_steps',2.5),
    ('perception','confidence',float('nan')), ('perception','stable_frames',0)])
def test_inconsistent_configuration_is_rejected_before_motion(section, key, value):
    root = config()
    root['cutting'][section][key] = value
    with pytest.raises(ValueError):
        validate(root)


def test_duplicate_yaml_does_not_silently_override_limits():
    with pytest.raises(ValueError, match='duplicate YAML key'):
        yaml.load('rail_pwm: 140\nrail_pwm: 255\n', Loader=UniqueLoader)


def test_image_only_observation_never_grants_motion():
    root = config(); scene = CutScene(root); renderer = SyntheticCluster(root)
    scene.lock.click = (320,240)
    _, depth, ds, stamp = renderer.frame([0,0,.1,np.pi/2],[600,600,320,240],1,640,480,count=1)
    selected = scene.select(ds,stamp)
    out = scene.evaluate(ds,selected,depth*.0001,[600,600,320,240],None,stamp,None,True)
    assert out['candidate'] is not None
    assert out['action'] is None and out['reason'] == 'camera_candidate_only_no_arm_pose'


def test_stale_image_cannot_retain_cut_permission():
    root = config(); scene = CutScene(root); renderer = SyntheticCluster(root)
    pose, ee = [.1,.25,.1,np.pi/2], {'pot1':1900,'enc4':0}
    scene.lock.click=(320,240)
    out, ds, depth = observe(scene,renderer,pose,ee,0,count=1)
    stale = scene.evaluate(ds,scene.lock.track,depth*.0001,[600,600,320,240],pose,2,ee,False)
    assert stale['action'] is None and stale['reason'] == 'stale_image_pose_or_ee'


def test_stem_trace_stops_before_a_common_junction():
    cfg = config()['cutting']['perception']
    fruit = np.zeros((120,120), np.uint8)
    cv2.circle(fruit,(60,90),12,1,-1)
    stem = np.zeros_like(fruit)
    cv2.line(stem,(60,78),(60,25),1,3)
    cv2.line(stem,(25,25),(95,25),1,3)
    selected = fruit.astype(bool)
    path, _ = branch_path(stem>0,[selected],selected,np.zeros_like(selected),cfg)
    assert path is not None
    assert np.all(abs(path[:,0]-60) <= 2) and path[-1,1] >= 24
