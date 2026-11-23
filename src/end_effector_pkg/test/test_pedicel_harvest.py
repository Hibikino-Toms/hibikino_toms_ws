"""Protocol-level handover gates. No ROS node, port, camera or motor is opened."""
from types import SimpleNamespace
import pytest
from end_effector_pkg.pedicel_harvest_node import PedicelHarvest


class Handover(SimpleNamespace):
    _fresh_scene = PedicelHarvest._fresh_scene
    _handover = PedicelHarvest._handover

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100_000_000_000))

    def _fresh_arm_state(self):
        return self.arm

    def _phase(self, phase, reason):
        self.phase = phase


def handover():
    return Handover(phase='APPROACH', session='node_instance', eligible_sequence=1,
        consumed=set(), identity=None, cut={'perception':{'observation_max_age_sec':.3}},
        scene={'stamp':99.9,'epoch':'camera_instance','target_id':7,'target_visible':True},
        arm={'sequence':2, 'state':'HARVEST_HOLD', 'reason':'approach_complete',
             'hold_ready':True, 'arrival_target':{'vision_epoch':'camera_instance','track_id':7}})


def test_handover_consumes_a_new_completion_once():
    h = handover()
    assert h._handover()[0]
    assert h.identity == ('camera_instance',7)
    h.phase = 'APPROACH'
    assert not h._handover()[0]


@pytest.mark.parametrize('field,value', [('sequence',1),('reason','operator_hold'),
    ('hold_ready',False),('state','FAULT'),
    ('arrival_target',{'vision_epoch':'old_camera','track_id':7})])
def test_old_or_unsettled_or_different_completion_does_not_close(field,value):
    h = handover(); h.arm[field] = value
    assert not h._handover()[0]
    assert not h.consumed


def test_restart_cannot_use_a_retained_completion_before_observing_approach():
    h=handover(); h.eligible_sequence=None
    assert not h._handover()[0]
    h.eligible_sequence=1; h.scene['stamp']=99.
    assert not h._handover()[0]


@pytest.mark.parametrize('target,accepted', [(-1,True),(-2,False),(0,False),(1,False)])
def test_image_proposal_cannot_skip_counts_or_reverse_actual_insertion(target,accepted):
    moves=[]
    scene={'action':{'kind':'rail','target':target},'stamp':99.9,'calibration_missing':[]}
    h=SimpleNamespace(phase='ALIGN',cycle_start=99.,phase_start=99.,last_observation_stamp=0.,
        _fresh_scene=lambda:scene,
        _fresh_arm_state=lambda:{'state':'HARVEST_HOLD','reason':'approach_complete','hold_ready':True},
        motion={'max_cycle_sec':120.,'roll_tolerance_counts':20.,'insertion_step_m':.0024},
        cut={'calibration':{'roll_reference_count':1900,'rail_counts_per_m':-416.6666666666667}},
        entry_started=False,_ee_move=lambda *args:moves.append(args))
    PedicelHarvest._operate(h,100.,{'pot1':1900,'enc4':0},True)
    assert bool(moves)==accepted
