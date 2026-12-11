"""Offline fruit identity, arrival, memory and Nav2 resumption contracts."""
import copy
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from vision_pkg.modules.cluster_observer import ClusterObserver
from harvest_task_pkg.patrol_core import (
    ArrivalGate, StopApproachLimit, TargetMemory, choose_group, match_scout_position,
)
from harvest_task_pkg.patrol_settings import validate

ROOT=Path(__file__).resolve().parents[3]
CFG=yaml.safe_load((ROOT/'src/harvest_task_pkg/config/patrol_approach.yaml').read_text())


def fruit(x,y=240,depth=.3):
    return dict(center=[x,y],box=[x-20,y-20,x+20,y+20],confidence=.95,
                depth_m=depth,mask=None,ripeness=dict(status='RIPE',score=.9))


def test_stop_approach_limit_requires_displacement_from_return_and_same_odom_frame():
    limit = StopApproachLimit(dict(max_attempts=2, minimum_displacement_m=.4))
    limit.record_attempt(('odom', 0., 0.))
    assert limit.allows_selection(('odom', .1, 0.), mobile=True)
    limit.record_attempt(('odom', .1, 0.))
    assert not limit.allows_selection(('odom', 1., 0.), mobile=True)  # Return still pending.
    limit.record_return(('odom', .2, 0.))
    assert not limit.allows_selection(None, mobile=True)
    assert not limit.allows_selection(('odom', .59, 0.), mobile=True)
    assert not limit.allows_selection(('new_odom', 10., 0.), mobile=True)
    assert not limit.allows_selection(('new_odom', 10., .399), mobile=True)
    assert limit.allows_selection(('new_odom', 10., .4), mobile=True)
    assert not limit.attempts and not limit.waiting_for_travel


@pytest.mark.parametrize('mode', ['navigation', 'straight', 'stationary'])
def test_approach_cap_keeps_patrol_detection_and_uses_latest_candidate_at_release(mode):
    from unittest.mock import Mock
    from harvest_task_pkg.patrol_supervisor import PatrolSupervisor

    p = PatrolSupervisor.__new__(PatrolSupervisor)
    p.mode = 'stationary' if mode == 'stationary' else 'navigation'
    p.straight = mode == 'straight'
    p.cfg = copy.deepcopy(CFG)
    p.nc, p.pc, p.rc = p.cfg['navigation'], p.cfg['patrol'], {'enabled': True}
    p.scout_cfg, p.scout_enabled = {}, True
    p.route = [object()]
    p.recovery = None
    p.state, p.request_mode, p.started = 'RETURNING', 'RETURN', 10.
    p.preparing_initialization = False
    p.session, p.cycle, p.request_id = 'test', 2, 13
    p.odom = ({'frame': 'odom', 'pose': [.2, 0., 0.], 'stamp': 30.}, 11.)
    p.tracker = ({'arrived': True, 'stopped': True, 'exploration_ready': True,
                  'measurement_stamp': 30., 'mode': 'RETURN'}, 11.)
    p.stop_approach_limit = StopApproachLimit(dict(max_attempts=2, minimum_displacement_m=.4))
    p.stop_approach_limit.record_attempt(('odom', 0., 0.))
    p.stop_approach_limit.record_attempt(('odom', .1, 0.))
    p.target = {'id': 3}
    p.scout_scene = None
    p.last_selection = 11.5
    p.memory = TargetMemory(p.cfg['memory'])
    p.arrival = SimpleNamespace(since=None)
    p.retarget_used_ids = set()
    p.expected_tracker = lambda expected: p.tracker[0]['mode'] == expected
    p.valid_stamp = lambda *args: True
    p.scene_fresh = p.active_scene_fresh = p.base_stopped = lambda: True
    p.fresh = lambda sample: sample is not None
    p.get_publishers_info_by_topic = lambda topic: []
    p.preparation_blockers = lambda: []
    p.ros_time = lambda: 30.
    p.target_context = lambda: (p.odom[0]['pose'], None)
    p.odom_pose_at = lambda stamp: p.odom[0]['pose']
    p.get_logger = Mock()
    p.send_navigation = Mock()
    p.nav_send = p.nav_handle = None
    p.cancel_navigation = Mock()
    p.navigation_event = Mock()

    p.step(11.)
    p.tracker[0]['mode'] = 'EXPLORE'
    if mode == 'stationary':
        assert p.state == 'PREPARING_SEARCH'
        p.step(11.1)
        assert p.state == 'READY_TO_START' and p.stop_approach_limit.attempts == 2
        assert p.service('start', SimpleNamespace()).success
        assert p.state == 'PATROL' and p.stop_approach_limit.attempts == 0
        return

    def observe(x, received, target_id):
        p.odom = ({'frame': 'odom', 'pose': [x, 0., 0.], 'stamp': 30.}, received)
        group = dict(id=target_id, center=[320, 240], edge_clipped=False, confidence=.95,
                     detection_window_ready=True, detection_window_frames=10,
                     detection_fraction=1., ripe_fraction=1., center_tracking_m=[.05, .4, .15])
        p.scout_scene = (dict(session='test', cycle=2, request=p.request_id,
                             capture_stamp=30., target_pixel=[320, 240], width=640, height=480,
                             groups=[group]), received)

    assert p.state == 'PATROL' and p.stop_approach_limit.origin == ('odom', .2, 0.)
    observe(.59, 11.1, 8)
    p.step(11.1)
    assert p.state == 'PATROL' and p.request_mode == 'EXPLORE' and p.uses_scout_scene()
    assert p.target is None and p.last_selection == float('-inf')
    observe(.60, 11.2, 9)
    p.step(11.2)
    assert p.state == 'STOPPING_BASE' and p.target['id'] == 9
    assert p.stop_approach_limit.attempts == 1
    assert p.send_navigation.call_count == (2 if mode == 'navigation' else 0)


def test_single_and_coherent_multiple_fruits_and_separate_depth():
    c=ClusterObserver(CFG['clusters'],640,480)
    groups,_=c.update([fruit(300),fruit(345)],1.)
    assert len(groups)==1 and len(groups[0]['members'])==2
    assert groups[0]['depth_m']==.3
    assert not groups[0]['botanical_connection_verified']
    c=ClusterObserver(CFG['clusters'],640,480)
    groups,_=c.update([fruit(300,depth=.2),fruit(345,depth=.4)],1.)
    assert len(groups)==2
    groups,_=c.update([fruit(300,depth=None)],1.1)
    assert groups[0]['grouping']=='provisional_visual_group'


def test_nearest_depth_not_mean_or_background_and_stable_member_centroid():
    c=ClusterObserver(CFG['clusters'],640,480)
    groups,_=c.update([fruit(300,depth=.25),fruit(345,depth=.30)],1.)
    assert groups[0]['depth_m']==.25
    assert c.lock(groups[0]['id'])
    _,selected=c.update([fruit(302,depth=.25),fruit(347,depth=.30)],1.1)
    assert selected['center'][0]==pytest.approx(322.5+.35*2)


def test_lock_survives_short_loss_without_neighbor_substitution():
    c=ClusterObserver(CFG['clusters'],640,480)
    groups,_=c.update([fruit(240),fruit(500)],1.)
    target=groups[0]['id']
    assert c.lock(target)
    _,selected=c.update([fruit(500)],1.1)
    assert selected is None and c.reason=='locked_group_lost'
    _,selected=c.update([fruit(245),fruit(500)],1.2)
    assert selected['id']==target


def test_confidence_hysteresis_keeps_locked_fruit_but_does_not_acquire_weak_detection():
    c=ClusterObserver(CFG['clusters'],640,480)
    weak=dict(fruit(300),confidence=.32)
    groups,_=c.update([weak],1.)
    assert not groups
    groups,_=c.update([fruit(300)],1.1)
    c.lock(groups[0]['id'])
    _,selected=c.update([dict(weak)],1.2)
    assert selected is not None
    _,selected=c.update([dict(fruit(500),confidence=.32)],1.3)
    assert selected is None and c.reason=='locked_group_lost'


def test_rejection_diagnostics_do_not_crash_on_malformed_detection():
    c=ClusterObserver(CFG['clusters'],640,480)
    groups,_=c.update([{}],1.)
    assert not groups
    assert c.association_diagnostics['rejected'][0]['reason']=='malformed_detection'


def test_split_merge_and_ambiguous_crossing_hold():
    c=ClusterObserver(CFG['clusters'],640,480)
    groups,_=c.update([fruit(300),fruit(345)],1.)
    c.lock(groups[0]['id'])
    _,selected=c.update([fruit(275),fruit(370)],1.1)
    assert selected is None and c.reason=='locked_group_split'
    c=ClusterObserver(CFG['clusters'],640,480)
    groups,_=c.update([fruit(270),fruit(370)],1.)
    c.lock(groups[0]['id'])
    _,selected=c.update([fruit(290),fruit(350)],1.1)
    assert selected is None and c.reason=='locked_group_merged'


def test_edge_roi_confirmation_and_ripeness_selection():
    c=ClusterObserver(CFG['clusters'],640,480)
    for k in range(26):
        detections=[fruit(10)]
        if k % 4 != 0:
            detections.extend([
                fruit(320,depth=.8),
                dict(fruit(270,depth=.3),ripeness=dict(status='UNRIPE')),
                dict(fruit(370,depth=None),ripeness=dict(status='UNRIPE')),
            ])
        groups,_=c.update(detections,1+k*.1,use_depth=False)
    memory=TargetMemory(CFG['memory'])
    chosen=choose_group(groups,CFG['selection'],[319.5,239.5],640,480,3.5,memory,[0,0,0],[0]*5)
    assert chosen['center'][0]==320
    assert chosen['ripe_fraction']==pytest.approx(1/3)
    assert .60<=chosen['detection_fraction']<1.
    for g in groups:
        g['ripe_fraction']=0
    assert choose_group(groups,CFG['selection'],[320,240],640,480,3.5,memory,[0]*3,[0]*5) is None


def test_arrival_requires_valid_depth_dwell_and_hysteresis():
    gate=ArrivalGate(CFG['arrival'])
    observation=dict(pixel_error=[3,20],depth_m=.154,desired_distance_m=.15,
                     valid=True,depth_control_ready=True)
    assert not gate.update(observation,0)
    assert gate.update(observation,.7)
    assert not gate.update(dict(observation,depth_m=None),.8)
    assert gate.since is None
    assert not gate.update(dict(observation,pixel_error=[10,20]),1.)
    assert not gate.update(dict(observation,pixel_error=[10,20]),1.,relaxed=True)
    assert gate.update(dict(observation,pixel_error=[10,20]),1.7,relaxed=True)


def test_memory_is_local_expiring_and_does_not_rely_on_track_id():
    m=TargetMemory(CFG['memory'])
    g=dict(id=1,normalized_center=[.5,.5],signature=[2,.9])
    m.remember(g,[0,0,0],[0]*5,1.,'approach_checked')
    assert m.excluded(dict(g,id=999),[.1,0,0],[0]*5,2.)
    assert not m.excluded(g,[1,0,0],[0]*5,2.)
    assert not m.excluded(g,[0,0,0],[0]*5,100.)


def test_configuration_invalid_input():
    assert validate(copy.deepcopy(CFG))
    for key,value in [('roi_ratio',[.8,0,.2,1]),('require_ripe','false'),
                      ('d405_roi_ratio',[.2,0,float('nan'),1]),('d435_roi_ratio',[.8,0,.2,1]),
                      ('d435_detection_min_fraction',1.1),('d435_detection_min_fraction',float('nan')),
                      ('d435_max_distance_m',0),('d435_max_distance_m',float('inf'))]:
        c=copy.deepcopy(CFG)
        c['selection'][key]=value
        with pytest.raises(ValueError):
            validate(c)


def test_scout_memory_matches_side_facing_truss_after_base_moves():
    from types import SimpleNamespace
    from harvest_task_pkg.patrol_supervisor import PatrolSupervisor

    node = SimpleNamespace(scout_cfg={'tracking_forward_yaw_in_base_deg':90.0})
    to_odom = PatrolSupervisor.tracking_point_to_odom
    memory = TargetMemory(CFG['memory'])
    before = to_odom(node,[.146,.526,.265],[.835,-.003,-.013])
    same = to_odom(node,[.002,.515,.262],[.985,-.004,.006])
    neighbour = to_odom(node,[.377,.535,.254],[.985,-.004,.006])
    memory.remember_metric(before,4,'D435',10.,'approach_checked')
    assert memory.matched_metric_groups({5:same,7:neighbour},'D435',26.,.10) == {5}


def test_d405_and_d435_select_with_their_own_roi():
    config = copy.deepcopy(CFG)
    selection = config['selection']
    del selection['roi_ratio']
    selection.update(d405_roi_ratio=[0.40, 0.15, 0.65, 0.95],
                     d435_roi_ratio=[0.40, 0.15, 0.60, 0.95])
    validate(config)

    group = dict(id=1, center=[396, 167], confidence=0.95, edge_clipped=False,
                 detection_window_ready=True, detection_window_frames=10, detection_fraction=1.0,
                 ripe_fraction=1.0, center_tracking_m=[0.05, 0.3, 0.17])
    args = ([320, 240], 640, 480, 3.0, None, None, None)
    assert choose_group([group], selection, *args)['id'] == 1
    assert choose_group([group], selection, *args, require_metric=True, source='d435') is None
    assert choose_group([group], CFG['selection'], *args, require_metric=True, source='d435')['id'] == 1


def test_scout_prefers_lowest_3d_truss_before_image_center_score():
    selection = dict(CFG['selection'], d435_roi_ratio=[.30, .15, .65, .99])
    high = dict(id=1, center=[320, 240], confidence=.99, edge_clipped=False,
                detection_window_ready=True, detection_window_frames=10, detection_fraction=1.0,
                ripe_fraction=1.0, center_tracking_m=[.05, .65, .15])
    low = dict(high, id=2, center=[320, 410], confidence=.85,
               center_tracking_m=[.05, .85, -.06])
    lower_in_image = dict(high, id=3, center=[320, 446],
                          center_tracking_m=[.05, .55, .02])
    no_depth = dict(high, id=4, center_tracking_m=None)
    tied_height = dict(low, id=5, center=[320, 430])
    groups = [high, lower_in_image, no_depth, tied_height, low]
    args = ([320, 240], 640, 480, 3.0, None, None, None)
    assert choose_group(groups, selection, *args, require_metric=True, source='d435')['id'] == 2
    assert choose_group(groups, selection, *args)['id'] == 1


def test_d435_can_select_lower_truss_with_two_of_five_confirmed_frames():
    config = copy.deepcopy(CFG)
    config['selection'].update(d435_detection_min_fraction=.4, detection_min_fraction=.5,
                               detection_min_frames=3, d435_roi_ratio=[.30, .15, .65, .99])
    selection = validate(config)['selection']
    high = dict(id=9, center=[223, 262], confidence=.95, edge_clipped=False, merged=False,
                detection_window_ready=True, detection_window_frames=5, detection_fraction=3/5,
                ripe_fraction=1., center_tracking_m=[-.06, .73, .147])
    low = dict(high, id=16, center=[196, 431], detection_fraction=2/5,
               center_tracking_m=[-.09, .69, -.066])
    args = ([320, 240], 640, 480, 3., None, None, None)
    assert choose_group([high, low], selection, *args, require_metric=True, source='d435')['id'] == 16
    assert choose_group([high, dict(low, detection_fraction=1/5)], selection,
                        *args, require_metric=True, source='d435')['id'] == 9
    assert choose_group([high, dict(low, center_tracking_m=None)], selection,
                        *args, require_metric=True, source='d435')['id'] == 9
    assert choose_group([dict(low, center=[320, 300])], selection, *args, source='d405') is None


@pytest.mark.parametrize('distance, expected', [(0.899, 1), (0.90, 2), (0.901, 2), (None, 2)])
def test_d435_excludes_truss_at_or_beyond_maximum_distance(distance, expected):
    selection = dict(CFG['selection'], d435_max_distance_m=.90)
    low = dict(id=1, center=[320, 240], confidence=.99, edge_clipped=False, merged=False,
               detection_window_ready=True, detection_window_frames=10, detection_fraction=1.,
               ripe_fraction=1., center_tracking_m=[.2, .87, .10], scout_distance_m=distance)
    high = dict(low, id=2, center_tracking_m=[.2, .76, .15], scout_distance_m=.80)
    args = ([320, 240], 640, 480, 3., None, None, None)
    assert choose_group([low, high], selection, *args, require_metric=True, source='d435')['id'] == expected
    assert choose_group([low], selection, *args, source='d405')['id'] == 1


@pytest.mark.parametrize('center,box,scout_eligible', [
    ([318, 446], [293, 415, 356, 477], True),
    ([320, 74], [288, 12, 352, 114], True),
    ([320, 460], [292, 430, 348, 480], False),
    ([25, 240], [5, 220, 45, 260], False),
    ([615, 240], [595, 220, 635, 260], False),
])
def test_scout_uses_roi_center_vertically_and_keeps_horizontal_edge_margin(
        center, box, scout_eligible):
    detection = dict(fruit(*center), box=box, point_tracking_m=[0.05, 0.65, -0.06])
    selection = dict(CFG['selection'], d435_roi_ratio=[0., .15, 1., .95],
                     d405_roi_ratio=[0., .15, 1., .95])
    args = ([320, 240], 640, 480, 3.0, None, None, None)
    for source, allow_vertical in [('d435', True), ('d405', False)]:
        observer = ClusterObserver(CFG['clusters'], 640, 480,
                                   allow_vertical_clipping=allow_vertical)
        for stamp in np.linspace(1., 3., 11):
            groups, _ = observer.update([detection], stamp, use_depth=not allow_vertical)
        selected = choose_group(groups, selection, *args, require_metric=True, source=source)
        assert (selected is not None) == (allow_vertical and scout_eligible)


def test_cancel_does_not_advance_route_and_same_goal_is_reissued():
    from harvest_task_pkg.patrol_supervisor import PatrolSupervisor
    from action_msgs.msg import GoalStatus
    p=PatrolSupervisor.__new__(PatrolSupervisor)
    p.nav_token=1
    p.nav_handle=object()
    p.nav_cancel=object()
    p.route=[dict(x=1,y=2,yaw=.3),dict(x=3,y=4,yaw=.5)]
    p.route_index=0
    p.resume_goal=copy.deepcopy(p.route[0])
    p.state='STOPPING_BASE'
    future=SimpleNamespace(result=lambda:SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
    p.on_nav_result(future,1)
    assert p.route_index==0 and p.resume_goal==p.route[0]
    p.state='PATROL'
    goal_future=SimpleNamespace(add_done_callback=lambda callback:None)
    sent=[]
    p.nav_client=SimpleNamespace(server_is_ready=lambda:True,
        send_goal_async=lambda goal,**kwargs:sent.append(goal) or goal_future)
    p.nav_send=None
    p.nc=CFG['navigation']
    p.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:__import__(
        'builtin_interfaces.msg',fromlist=['Time']).Time(sec=1)))
    p.send_navigation()
    assert sent[0].pose.pose.position.x==1 and sent[0].pose.pose.position.y==2
    p.on_nav_result(SimpleNamespace(result=lambda:SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED)),2)
    assert p.route_index==1 and p.resume_goal is None


def test_late_success_after_interruption_preserves_target():
    from harvest_task_pkg.patrol_supervisor import PatrolSupervisor
    from action_msgs.msg import GoalStatus
    p=PatrolSupervisor.__new__(PatrolSupervisor)
    p.nav_token=1
    p.nav_handle=p.nav_cancel=object()
    p.route_index=0
    p.resume_goal=dict(x=1,y=2,yaw=.3)
    p.state='STOPPING_BASE'
    p.on_nav_result(SimpleNamespace(result=lambda:SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED)),1)
    assert p.route_index==0 and p.resume_goal['x']==1


def test_mask_failure_never_uses_background_depth():
    from vision_pkg.modules.image_servo import robust_depth
    cfg=yaml.safe_load((ROOT/'src/vision_pkg/config/vision_xy_tracking.yaml').read_text())['target']
    depth=np.full((30,30),3000,np.uint16)
    mask=np.zeros((30,30),bool)
    mask[10:20,10:20]=True
    depth[mask]=0
    assert robust_depth(depth,mask,(15,15),.0001,cfg) is None


def test_locked_merge_remains_ambiguous_on_following_frames():
    c=ClusterObserver(CFG['clusters'],640,480)
    groups,_=c.update([fruit(270),fruit(370)],1.)
    c.lock(groups[0]['id'])
    for stamp in (1.1,1.2,1.3):
        _,selected=c.update([fruit(290),fruit(350)],stamp)
        assert selected is None and c.reason=='locked_group_merged'


def test_dense_triangle_does_not_treat_already_assigned_matches_as_ambiguity():
    c=ClusterObserver(CFG['clusters'],640,480)
    objects=[fruit(300,240),fruit(330,220),fruit(360,240)]
    groups,_=c.update(objects,1.)
    assert len(groups)==1
    c.lock(groups[0]['id'])
    for k in range(1,20):
        _,selected=c.update(copy.deepcopy(objects),1.+k*.1)
        assert selected is not None and c.reason=='locked'


def test_compact_six_fruit_group_but_not_an_unbounded_row():
    c=ClusterObserver(CFG['clusters'],640,480)
    groups,_=c.update([fruit(x,y) for y in (220,260) for x in (280,320,360)],1.)
    assert len(groups)==1 and len(groups[0]['members'])==6
    c=ClusterObserver(CFG['clusters'],640,480)
    groups,_=c.update([fruit(x) for x in range(100,501,40)],1.)
    assert len(groups)>1


def test_protocol_rejects_old_boot_old_cycle_and_expired_visual_commands():
    import json
    import threading
    import time
    from arm_controller_pkg.arm_controller_patrol_tracker import PatrolTracker
    p=PatrolTracker.__new__(PatrolTracker)
    p.boot_id='current-tracker'
    p.owner=None
    p.request=None
    p.goal_lock=threading.Lock()
    p.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int(10e9)))
    d=dict(tracker_boot=p.boot_id,vision_boot='vision',session='session',cycle=1,request=3,
           mode='APPROACH',target_id=1,stamp=10.)
    p.command_callback(SimpleNamespace(data=json.dumps(dict(d,tracker_boot='old-tracker'))))
    assert p.request is None
    p.command_callback(SimpleNamespace(data=json.dumps(d)))
    assert p.request[0]['request']==3
    p.command_callback(SimpleNamespace(data=json.dumps(dict(d,request=2,cycle=0,stamp=10.01))))
    assert p.request[0]['request']==3
    p.command_callback(SimpleNamespace(data=json.dumps(dict(d,request=4,cycle=0,stamp=10.01))))
    assert p.request[0]['request']==3
    # Same request ID may refresh the lease, but cannot change the motion mode.
    p.command_callback(SimpleNamespace(data=json.dumps(dict(d,mode='RETURN',stamp=10.02))))
    assert p.request[0]['mode']=='APPROACH'
    p.mode='APPROACH'
    p.mc=CFG['mechanism']
    p.z_control=SimpleNamespace(cfg=dict(observation_timeout_sec=.3))
    p.last_visual_stamp=0.
    p.last_visual=None
    p.motion_issue=None
    p.visual_callback(SimpleNamespace(data=json.dumps(dict(d,request=2,goal=[0,.5,1.57],z=None))))
    assert p.last_visual is None
    p.request=(d,time.monotonic()-2)
    p.visual_callback(SimpleNamespace(data=json.dumps(dict(d,goal=[0,.5,1.57],z=None))))
    assert p.last_visual is None
    p.latest=None
    p.goal_callback(SimpleNamespace())
    assert p.latest is None  # Legacy PoseStamped never authorises motion.


def test_hardware_ports_are_not_opened_by_launch_diagnostics_or_close():
    from arm_controller_pkg.modules.lazy_backend import LazyBackend
    calls=[]
    backend=LazyBackend(lambda:calls.append('opened') or SimpleNamespace(
        tick=lambda now:'state',close=lambda:calls.append('closed'),stop=lambda:calls.append('stopped')))
    assert backend.last_state is None
    backend.close()
    backend.stop()
    assert calls==[]
    assert backend.tick(1)=='state'
    backend.close()
    assert calls==['opened','closed']


@pytest.mark.parametrize('case',['sensor_disconnect','tracker_disconnect','motor_fault','manual_intervention'])
def test_supervisor_faults_keep_motion_gated_and_do_not_retry(case):
    import time
    from harvest_task_pkg.patrol_supervisor import PatrolSupervisor
    p=PatrolSupervisor.__new__(PatrolSupervisor)
    p.scout_enabled=False
    p.pending_start=False
    p.state='APPROACH'
    p.target=None
    p.request_id=5
    p.cycle=1
    p.session='session'
    p.mode='stationary'
    p.request_mode='APPROACH'
    p.pc=CFG['patrol']
    p.rc=CFG['recovery']
    p.nc=CFG['navigation']
    p.cfg=CFG
    p.ros_time=lambda:10.
    p.fresh=lambda sample: sample is not None
    p.tracker=None if case=='tracker_disconnect' else (
        dict(fault='range' if case=='motor_fault' else None,measurement_stamp=10.),time.monotonic())
    p.scene=None if case=='sensor_disconnect' else (dict(stamp=10.,capture_stamp=10.),time.monotonic())
    p.get_publishers_info_by_topic=lambda topic:[1,2] if case=='manual_intervention' else [1]
    p.cancel_navigation=lambda:None
    p.report=lambda *args:None
    p.get_logger=lambda:SimpleNamespace(info=lambda text:None)
    stops=[]
    p.drive_pub=SimpleNamespace(publish=lambda msg:stops.append(msg))
    p.step(time.monotonic())
    assert p.state=='FAULT' and p.request_mode=='STOP' and stops
    request=p.request_id
    p.step(time.monotonic())
    assert p.state=='FAULT' and p.request_id==request


@pytest.mark.parametrize('scout_distance_m', [.8, .9])
def test_d435_reassociates_renumbered_target_after_measured_stop(monkeypatch, scout_distance_m):
    from harvest_task_pkg import patrol_supervisor

    now = 10.0
    monkeypatch.setattr(patrol_supervisor, 'time', SimpleNamespace(monotonic=lambda: now))
    p = patrol_supervisor.PatrolSupervisor.__new__(patrol_supervisor.PatrolSupervisor)
    p.state, p.request_mode, p.started = 'STOPPING_BASE', 'EXPLORE', 9.0
    p.session, p.cycle, p.request_id = 'session', 1, 6
    p.mode, p.straight = 'navigation', None
    p.cfg = dict(CFG, selection=dict(CFG['selection'], d435_max_distance_m=.9))
    p.pc, p.nc = CFG['patrol'], CFG['navigation']
    p.scout_enabled, p.scout_cfg = True, dict(frame_timeout_sec=1.0)
    p.nav_send = p.nav_handle = None
    p.stop_approach_limit = None
    p.target_source, p.target = 'd435', dict(id=7)
    p.scout_target_map = [0.68, 0.0, -0.06]
    p.last_target_seen = now - 0.5
    odom = dict(stamp=now, frame='odom', pose=[0.08, 0.0, 0.0])
    p.odom = (odom, now)
    p.odom_history = [odom]
    p.odom_still_since = None
    p.ros_time = lambda: now
    p.get_publishers_info_by_topic = lambda topic: [1]
    p.get_logger = lambda: SimpleNamespace(info=lambda message: None)

    identity = dict(session=p.session, cycle=p.cycle, request=p.request_id, stamp=now)
    target = dict(id=32, center_tracking_m=[0.0, 0.60, -0.06], ripe_fraction=1.0,
                  scout_distance_m=scout_distance_m)
    unrelated = dict(id=14, center_tracking_m=[0.0, 0.60, 0.10], ripe_fraction=1.0)
    p.scout_scene = (dict(identity, capture_stamp=now, valid=True, selected_id=None,
                         groups=[unrelated, target]), now)
    p.tracker = (dict(identity, measurement_stamp=now, mode='EXPLORE', stopped=True), now)

    p.step(now)
    assert p.state == 'STOPPING_BASE'

    p.odom_still_since = now - p.nc['stop_confirm_sec'] - 0.01
    p.step(now)
    if scout_distance_m == .9:
        assert p.state == 'STOPPING_BASE' and p.target['id'] == 7
        return
    assert (p.state, p.request_mode) == ('COARSE_ALIGNMENT', 'COARSE')
    assert p.target == target and p.scout_target_id == 32
    assert p.scout_target_world == target['center_tracking_m']


@pytest.mark.parametrize('scout_sends_empty_frames', [True, False])
def test_coarse_alignment_finishes_before_d405_reacquisition(monkeypatch, scout_sends_empty_frames):
    from harvest_task_pkg import patrol_supervisor

    now = 10.0
    monkeypatch.setattr(patrol_supervisor, 'time', SimpleNamespace(monotonic=lambda: now))
    p = patrol_supervisor.PatrolSupervisor.__new__(patrol_supervisor.PatrolSupervisor)
    p.pending_start = False
    p.state, p.request_mode, p.started = 'COARSE_ALIGNMENT', 'COARSE', 1.0
    p.session, p.cycle, p.request_id = 'session', 2, 14
    p.straight, p.mode, p.stationary_confirmed = False, 'stationary', True
    p.pc, p.nc, p.cfg = CFG['patrol'], CFG['navigation'], CFG
    p.scout_enabled = True
    p.scout_cfg = dict(frame_timeout_sec=1.0, coarse_timeout_sec=90.0, d405_acquire_timeout_sec=20.0)
    p.scout_target_world = [0.12, 0.65, 0.15]
    p.target_source, p.target = 'd435', dict(id=5)
    p.last_target_seen = 4.0
    p.scout_scene = (dict(stamp=now, capture_stamp=now, valid=True, groups=[]), now) if scout_sends_empty_frames else None
    p.scene = None
    p.ros_time = lambda: now
    p.get_publishers_info_by_topic = lambda topic: [1]
    p.get_logger = lambda: SimpleNamespace(info=lambda message: None)
    p.arrival = SimpleNamespace(since=None)
    p.approach_yaw_rad = np.pi / 2
    p.memory = None
    p.target_context = lambda: (None, None)
    group = dict(id=8)
    monkeypatch.setattr(patrol_supervisor, 'choose_group', lambda groups, *args: groups[0])

    tracker = dict(stamp=now, measurement_stamp=now, session=p.session, cycle=p.cycle,
                   request=p.request_id, mode='COARSE', arrived=False, stopped=False,
                   fault=None, ik_status='feasible')
    p.tracker = (tracker, now)
    p.step(now)
    assert p.state == 'COARSE_ALIGNMENT'
    assert p.scout_target_world == [0.12, 0.65, 0.15]

    tracker['arrived'] = True
    p.step(now)
    assert p.state == 'COARSE_ALIGNMENT'

    tracker['stopped'] = True
    p.step(now)
    assert (p.state, p.request_mode) == ('D405_ACQUIRE', 'HOLD')
    assert p.target is None

    p.step(now)
    assert p.state == 'D405_ACQUIRE'
    tracker.update(mode='HOLD', request=p.request_id)
    scene = dict(stamp=now, capture_stamp=now, session=p.session, cycle=p.cycle,
                 request=p.request_id-1, groups=[group], target_pixel=[320, 240], width=640, height=480)
    p.scene = (scene, now)
    p.step(now)
    assert p.state == 'D405_ACQUIRE'

    scene['request'] = p.request_id
    p.step(now)
    assert p.state == 'APPROACH'
    assert (p.target_source, p.target) == ('d405', group)


@pytest.mark.parametrize('recover_before_limit', [True, False])
def test_d405_z_search_on_visible_ripe_fruit_in_clipped_group(recover_before_limit):
    from harvest_task_pkg.patrol_supervisor import PatrolSupervisor

    transitions = []
    tracker = dict(stopped=True, arrived=False)
    group = dict(id=8, center=[420, 105], edge_clipped=True,
                 detection_window_ready=True, detection_window_frames=6, detection_fraction=1.0,
                 ripe_fraction=.5, confidence=.95, fruit_observations=[fruit(390, 100)])
    scene = dict(session='s', cycle=1, request=5, capture_stamp=10.0,
                 groups=[group], target_pixel=[320, 240], width=640, height=480)
    p = SimpleNamespace(
        state='D405_ACQUIRE', session='s', cycle=1, request_id=5, started=9.0,
        d405_z_search_phase=None, d405_z_search_started=None,
        scout_cfg=dict(d405_z_search_enabled=True, coarse_timeout_sec=90.,
                       d405_acquire_timeout_sec=20.),
        cfg={'selection': dict(CFG['selection'], require_ripe=True)},
        tracker=(tracker, 10.), scene=(scene, 10.), memory=None,
        expected_tracker=lambda _: True, scene_fresh=lambda: True,
        base_stopped=lambda: True, nav_idle=lambda: True,
        target_context=lambda: (None, None), ros_time=lambda: 10.,
        valid_stamp=lambda *_: True, arrival=SimpleNamespace(since=None),
        approach_yaw_rad=np.pi / 2, report=lambda *_: None,
    )

    def transition(state, reason, mode):
        transitions.append((state, mode))
        p.request_id += 1

    p.transition = transition
    group['fruit_observations'][0]['center'][1] = 20  # Outside the D405 ROI.
    PatrolSupervisor.step_d405_acquire(p, 10.)
    assert not transitions
    group['fruit_observations'][0]['center'][1] = 100
    PatrolSupervisor.step_d405_acquire(p, 10.)
    assert p.d405_z_search_phase == 'raising'
    assert transitions == [('D405_ACQUIRE', 'HOLD')]
    scene['request'] = p.request_id
    if recover_before_limit:
        group['edge_clipped'] = False
        tracker['stopped'] = False
        PatrolSupervisor.step_d405_acquire(p, 11.)
        assert p.d405_z_search_phase == 'settling'
        assert transitions[-1] == ('D405_ACQUIRE', 'HOLD')
        scene['request'] = p.request_id
        PatrolSupervisor.step_d405_acquire(p, 11.1)
        assert transitions[-1] == ('D405_ACQUIRE', 'HOLD')
        tracker['stopped'] = True
        PatrolSupervisor.step_d405_acquire(p, 11.2)
        assert transitions[-1] == ('APPROACH', 'APPROACH')
    else:
        tracker['arrived'] = True
        PatrolSupervisor.step_d405_acquire(p, 11.)
        assert p.d405_z_search_phase == 'at_limit'
        scene['request'] = p.request_id
        PatrolSupervisor.step_d405_acquire(p, 12.1)
        assert transitions[-1] == ('RETURNING', 'RETURN')


def test_operator_stop_during_approach_and_clear_are_separate_from_restart():
    from harvest_task_pkg.patrol_supervisor import PatrolSupervisor
    p=PatrolSupervisor.__new__(PatrolSupervisor)
    p.state='APPROACH'
    p.pending_start=False
    p.hook_enabled=False
    p.request_mode='APPROACH'
    p.request_id=10
    p.cycle=2
    p.target=None
    p.get_logger=lambda:SimpleNamespace(info=lambda text:None)
    p.report=lambda *args:None
    p.cancel_navigation=lambda:None
    p.nav_idle=lambda:True
    p.base_stopped=lambda:True
    p.tracker=(dict(fault=None),0)
    p.drive_pub=SimpleNamespace(publish=lambda msg:None)
    assert not p.service('continue',__import__('std_srvs.srv',fromlist=['Trigger']).Trigger.Response()).success
    assert p.state=='APPROACH'
    assert p.service('stop',__import__('std_srvs.srv',fromlist=['Trigger']).Trigger.Response()).success
    assert p.state=='STOPPED' and p.request_mode=='STOP'
    assert p.service('clear_fault',__import__('std_srvs.srv',fromlist=['Trigger']).Trigger.Response()).success
    assert p.state=='IDLE' and not p.pending_start and p.request_mode=='STOP'


def test_expired_supervisor_lease_stops_without_opening_or_rearming_ports():
    import time
    from arm_controller_pkg.arm_controller_patrol_tracker import PatrolTracker
    p=PatrolTracker.__new__(PatrolTracker)
    p.boot_id='boot'
    p.request=(dict(session='s',cycle=1,request=1),time.monotonic()-2)
    p.mc=CFG['mechanism']
    p.mission_cfg=CFG
    p.expired_mission_token=None
    p.backend_active=True
    p.activation_failed=False
    faults=[]
    p._fault=lambda reason:faults.append(reason)
    p._control_tick()
    assert faults==['mission_command_lease_expired; restart required']


def test_status_during_slow_serial_read_preserves_measurement_and_original_stamp(monkeypatch):
    import json
    import rclpy
    from arm_controller_pkg.arm_controller_patrol_tracker import PatrolTracker
    monkeypatch.setattr(rclpy,'ok',lambda:True)
    published=[]
    p=SimpleNamespace(boot_id='boot',owner='session',request=({'cycle':1},0),applied=('session',1,3),
        mode='EXPLORE',tracking_ready=True,arrived=False,stopped=True,activation_failed=False,
        measurement_stamp=1.,last_measured_q=[0.,0.,0.],control_busy=True,
        diag=dict(reason='startup'),stage_goal_check=None,view_error=None,motion_issue=None,
        expired_mission_token=None,
        stop_diagnostics=dict(ready=True),
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int(2e9))),
        stage_position=lambda:0.,current_z=lambda:.005,
        solver=SimpleNamespace(forward_kinematics=lambda q:np.array([0,0,0])),
        y_control=SimpleNamespace(state=dict(homed=True)),z_control=SimpleNamespace(state=dict(homed=True)),
        mc=dict(exploration_joints_deg=[0,0,0],exploration_y_m=0,exploration_z_m=.005,
                joint_arrival_rad=.01,linear_arrival_m=.004),
        status_pub=SimpleNamespace(publish=lambda msg:published.append(json.loads(msg.data))))
    PatrolTracker.publish_mission_state(p)
    assert published[0]['joints']==[0,0,0]
    assert published[0]['exploration_ready']
    assert published[0]['measurement_stamp']==1. and published[0]['stamp']==2.


def test_group_id_and_lock_survive_short_detection_gap():
    observer=ClusterObserver(CFG['clusters'],640,480)
    groups,_=observer.update([fruit(300)],1.)
    group_id=groups[0]['id']
    assert observer.update([],1.1)==([],None)
    assert observer.lock(group_id)
    groups,selected=observer.update([fruit(301)],1.2)
    assert groups[0]['id']==group_id and selected['id']==group_id
    assert observer.reason=='locked'
    groups,selected=observer.update([fruit(500)],1.3)
    assert selected is None and observer.reason=='locked_group_lost'


def test_d405_recovers_expired_single_fruit_id_by_unique_3d_match():
    observer = ClusterObserver(dict(CFG['clusters'], fruit_gate_m=.035), 640, 480,
                               locked_reacquire_sec=12.0)
    target = dict(fruit(320), point_tracking_m=[0., .25, .10])
    neighbour = dict(fruit(410), point_tracking_m=[.06, .25, .10])
    groups, _ = observer.update([target, neighbour], 1.)
    # Select the single fruit, keeping the second fruit as an established neighbour.
    assert observer.lock(groups[0]['id'])
    group_id = groups[0]['id']
    original = target['fruit_id']
    assert observer.update([fruit(321, depth=None), neighbour], 1.1)[1]['id'] == group_id
    assert observer.update([neighbour], 4.2)[1] is None
    assert observer.update([neighbour], 4.3)[1] is None
    shifted = dict(fruit(245), point_tracking_m=[.005, .252, .10])
    _, selected = observer.update([shifted, neighbour], 4.4)
    assert selected['id'] == group_id and selected['members'] == [original]
    assert observer.association_diagnostics['recovered_anchor_ids'] == [original]


def test_d405_retained_fruit_needs_unambiguous_fresh_depth():
    observer = ClusterObserver(dict(CFG['clusters'], fruit_gate_m=.035), 640, 480,
                               locked_reacquire_sec=12.0)
    groups, _ = observer.update([dict(fruit(320), point_tracking_m=[0., .25, .10])], 1.)
    assert observer.lock(groups[0]['id'])
    assert observer.update([fruit(320, depth=None)], 4.1)[1] is None
    candidates = [dict(fruit(u), point_tracking_m=[x, .25, .10])
                  for u, x in [(316, -.002), (326, .003)]]
    assert observer.update(candidates, 4.2)[1] is None


def test_d405_switches_to_new_ripe_fruit_after_measured_stop():
    from unittest.mock import Mock
    from harvest_task_pkg.patrol_supervisor import PatrolSupervisor

    node = SimpleNamespace(
        cfg={'selection': dict(CFG['selection'], d405_retarget=dict(
            enabled=True, after_hold_sec=.8, radius_m=.10, max_switches=2))},
        rc=dict(wait_timeout_sec=45., target_reacquire_sec=8., fresh_samples=3,
                retry_delay_sec=1., stable_sec=.6),
        nc=dict(stop_timeout_sec=8.), pc=dict(status_timeout_sec=.8),
        recovery=dict(kind='target', reason='lost', attempt=1, resume_state='APPROACH',
                      resume_mode='APPROACH', started=10.0),
        target=dict(id=4, members=[8], center_tracking_m=[0., .25, .1]), target_source='d405',
        session='test', cycle=1, request_id=3, retarget_count=0,
        retarget_used_ids=set(), retarget_reference_m=None, arrival=SimpleNamespace(since=9.),
        tracker=({'measurement_stamp': 20.0, 'stopped': False}, 10.),
        expected_tracker=lambda mode: mode == 'HOLD', valid_stamp=lambda *_: True,
        base_stopped=lambda: True, nav_idle=lambda: True, scene_fresh=lambda: True,
        active_scene_fresh=lambda: True, locked_target_observation=lambda: None,
        uses_scout_scene=lambda: False, fresh=lambda _: True, straight=None,
        transition=Mock(), abandon_target=Mock(), cancel_navigation=Mock(), navigation_event=Mock(),
    )
    node.try_retarget_d405 = lambda *args: PatrolSupervisor.try_retarget_d405(node, *args)
    detections = [dict(id=i, center=[320, 240], point_tracking_m=[x, .25, .1],
                       ripeness={'status': ripe}) for i, x, ripe in
                  [(8, .01, 'RIPE'), (9, .02, 'UNRIPE'), (10, .04, 'RIPE'), (11, .20, 'RIPE')]]
    node.scene = (dict(session='test', cycle=1, request=3, capture_stamp=20.01, width=640, height=480,
                       groups=[dict(id=4, members=[8, 9, 10, 11], fruit_observations=detections)]), 10.)
    PatrolSupervisor.step_recovery(node, 10.9)
    node.transition.assert_not_called()
    node.tracker[0]['stopped'] = True
    PatrolSupervisor.step_recovery(node, 11.0)
    PatrolSupervisor.step_recovery(node, 11.1)  # A duplicate frame does not count.
    node.scene[0]['capture_stamp'] = 20.2
    PatrolSupervisor.step_recovery(node, 11.2)
    node.transition.assert_not_called()
    node.scene[0]['capture_stamp'] = 20.3
    PatrolSupervisor.step_recovery(node, 11.3)
    assert node.target['id'] == 4 and node.target['target_fruit_id'] == 10
    assert node.retarget_count == 1 and node.retarget_used_ids == {8, 10}
    node.transition.assert_called_once_with('RECOVERING', 'D405 target lost; confirm alternative ripe fruit 10', 'HOLD')

    node.request_id = 4  # A new HOLD request was published for the new fruit.
    scene = node.scene[0]
    scene.update(request=4, selected_id=4, valid=True, selected={'anchor_ids': [8]})
    node.locked_target_observation = lambda: PatrolSupervisor.locked_observation(node)
    assert node.locked_target_observation() is None  # Same group, old fruit.
    scene['selected']['anchor_ids'] = [10]
    for now, stamp in [(12.4, 21.2), (12.7, 21.5), (13.1, 21.9)]:
        scene['capture_stamp'] = stamp
        PatrolSupervisor.step_recovery(node, now)
    assert node.recovery is None
    node.transition.assert_called_with('APPROACH', 'fresh observations and measured stop; resume APPROACH', 'APPROACH')


def test_d405_target_switch_requires_new_stopped_lock_and_clears_depth():
    import time
    from vision_pkg.modules.image_servo import ImageServo
    from vision_pkg.modules.patrol_vision import PatrolVision

    cfg = yaml.safe_load((ROOT/'src/vision_pkg/config/vision_grab_harvest.yaml').read_text())['tracking']['target']
    vision = PatrolVision.__new__(PatrolVision)
    vision.cfg = {'mechanism': {'command_lease_sec': .5}}
    vision.observer = ClusterObserver(CFG['clusters'], 640, 480)
    vision.scout_observer = None
    groups, _ = vision.observer.update([fruit(310), fruit(350)], 1.)
    group = groups[0]['id']
    first, second = groups[0]['members']
    assert vision.observer.lock(group, first)
    vision.applied = ('test', 1, 1)
    vision.approach_identity = ('test', 1, group, first)
    previous = ImageServo(cfg, 640, 480)
    previous.close_depths.append((1.0, .23))
    previous.close_depth_seen = True
    previous.blind_travel = .04
    vision.node = SimpleNamespace(servo=previous, target_cfg=cfg, width=640, height=480)
    command = dict(session='test', cycle=1, request=2, mode='APPROACH',
                   target_source='d405', target_id=group, target_fruit_id=second)
    vision.command = (command, time.monotonic())
    assert not vision.begin()
    assert vision.observer.locked['anchors'] == {first}
    vision.command = (dict(command, mode='HOLD'), time.monotonic())
    assert not vision.begin()
    assert vision.observer.locked['anchors'] == {second}
    vision.command = (dict(command, request=3), time.monotonic())
    assert vision.begin()
    assert not vision.node.servo.close_depths and vision.node.servo.close_depth_seen
    assert vision.node.servo.blind_travel == pytest.approx(.04)


def test_stopped_scout_can_match_rediscovered_id_at_previous_position():
    target = [1.34, -.07, .21]
    group = ({'id': 17}, [1.32, -.11, .21])
    distractor = ({'id': 19}, [1.36, -.24, .22])
    assert match_scout_position([distractor, group], target, .07, .02) == group
    similar = ({'id': 18}, [1.36, -.11, .21])
    assert match_scout_position([similar, group], target, .07, .02) is None


def test_scout_history_does_not_treat_old_fragment_as_a_merge():
    observer=ClusterObserver(CFG['clusters'],640,480,prefer_recent_tracks=True)
    groups,_=observer.update([fruit(285),fruit(328)],1.)
    group=groups[0]
    observer.group_history[2]=dict(group,id=2,members=[group['members'][1]])
    groups,_=observer.update([fruit(281),fruit(324)],1.2)
    assert groups[0]['id']==group['id']
    assert not groups[0]['merged']
    assert groups[0]['detection_hit_frames']==2
