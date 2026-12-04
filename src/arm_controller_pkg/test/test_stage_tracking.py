"""Offline allocation, real FK, concurrent motion and stop semantics."""
from pathlib import Path
from types import SimpleNamespace
import math
import numpy as np
import pytest
import yaml

from arm_controller_pkg.modules.ik_solver_arm3 import InverseKinematicsSolver
from arm_controller_pkg.modules.stage_tracking import LateralArmPlanner, ConcurrentPixelZ, YStageCoordinator, YStopFence
from arm_controller_pkg.modules.z_tracking import SimulatedZBackend
from y_axis_controller_pkg.backend import validate_config, SimulatedBackend

ROOT = Path(__file__).resolve().parents[3]
CFG = yaml.safe_load((ROOT/'src/vision_pkg/config/vision_xy_tracking.yaml').read_text())


def test_y_return_waits_for_stop_instead_of_cached_idle():
    old=dict(received=10.,device_stamp_ms=10000,phase=0,direction=0,reason='STOP_REQUESTED')
    fence=YStopFence(old,10.1,.2)
    assert not fence.ready(old,10.5)
    # A buffered packet must not become fresh just because it is read later.
    assert not fence.ready(dict(old,received=10.5),10.5)
    assert not fence.ready(dict(old,received=10.5,device_stamp_ms=10500,phase=4),10.5)
    assert not fence.ready(dict(old,received=10.2,device_stamp_ms=10200),10.2)
    assert fence.ready(dict(old,received=10.5,device_stamp_ms=10500),10.5)
    assert not fence.ready(dict(old,received=10.5,device_stamp_ms=10500,direction=1),10.5)


def test_y_stop_fence_device_clock_wrap():
    old=dict(received=10.,device_stamp_ms=2**32-20,phase=0,direction=0,reason='STOP_REQUESTED')
    fence=YStopFence(old,10.1,.2)
    assert fence.ready(dict(old,received=10.5,device_stamp_ms=400),10.5)


@pytest.mark.parametrize("stopped_pulses", [855, 866])
def test_grab_y_waits_for_stop_before_finishing_or_retrying(stopped_pulses):
    from arm_controller_pkg.arm_controller_grab_tracker import GrabTracker

    cfg = validate_config(CFG["y_stage_tracking"])
    sent = []
    stage = YStageCoordinator(SimpleNamespace(configured=True, send=sent.append), cfg, False)
    stage.phase = "READY"
    node = SimpleNamespace(
        y_control=stage, grab_y_stop_fence=None, grab_y_motion_active=True,
        grab_y=531 * cfg["m_per_pulse"], _hold_arm_only=lambda *_: None,
    )
    target = 852 * cfg["m_per_pulse"]
    tolerance = max(cfg["tolerance_pulses"], cfg["brake_pulses"]) * cfg["m_per_pulse"]

    def tick(stamp, pulses, phase, reason):
        stage.state = dict(
            enabled=True, homed=True, fault="NONE", phase=phase,
            direction=int(phase == 1), reason=reason, received=stamp,
            device_stamp_ms=round(stamp * 1000),
        )
        return GrabTracker._grab_y_pending(
            node, target, pulses * cfg["m_per_pulse"], tolerance, [0.0] * 3, stamp,
        )

    assert tick(10.0, 531, 0, "STOP_REQUESTED")
    assert tick(10.1, 836, 1, "POSITION_TRACKING")
    assert sent[-1].endswith(",852")
    sent.clear()
    assert tick(10.2, 853, 4, "TARGET_STOP_COMMAND")
    assert tick(10.3, stopped_pulses, 4, "TARGET_STOP_COMMAND")
    assert not sent
    assert tick(10.5, stopped_pulses, 0, "TARGET_STOP_COMMAND")
    assert tick(10.6, stopped_pulses, 4, "STOP_REQUESTED")
    assert tick(10.7, stopped_pulses, 0, "STOP_REQUESTED")
    assert sent == ["YSTOP"]
    still_pending = tick(10.9, stopped_pulses, 0, "STOP_REQUESTED")
    if stopped_pulses == 855:
        assert not still_pending
        assert not node.grab_y_motion_active
        assert node.grab_y == pytest.approx(855 * cfg["m_per_pulse"])
        assert not tick(11.0, 855, 0, "STOP_REQUESTED")
        assert sent == ["YSTOP"]
    else:
        assert still_pending
        assert len(sent) == 2 and sent[-1].startswith("YGOAL,")


def test_sim_y_home_rejects_stop_settling_like_real_pico():
    import time
    cfg=validate_config(dict(CFG['y_stage_tracking']))
    b=SimulatedBackend(cfg)
    b.enabled=True
    b.send('YSTOP')
    with pytest.raises(RuntimeError,match='HOME_REQUIRES_IDLE'):
        b.send('YHOME,1')
    now=time.monotonic()+cfg['settle_sec']+.01
    state=b.tick(now)
    assert state['phase']==0
    fence=YStopFence(dict(state,received=now-1,device_stamp_ms=state['device_stamp_ms']-1000),now-.5,cfg['settle_sec'])
    assert fence.ready(state,now)
    b.send('YHOME,1')
    assert b.phase==3


def test_serial_config_waits_for_post_disarm_idle_not_buffered_pre_disarm_report():
    from y_axis_controller_pkg.backend import SerialBackend
    class Port:
        def __init__(self):
            self.data=b''
        @property
        def in_waiting(self):
            return len(self.data)
        def read(self,size):
            result,self.data=self.data[:size],self.data[size:]
            return result
    b=SerialBackend.__new__(SerialBackend)
    b.port=Port();b.buffer=bytearray();b.cfg=validate_config(dict(CFG['y_stage_tracking']))
    b.verified=True;b.configured=False;b.config_sent=False;b.state=None
    b.started=b.received=10.;b.last_query=-math.inf
    b.startup_disarmed_at=b.startup_disarmed_device_stamp=None
    sent=[];b.send=sent.append
    def report(device_ms,phase,reason,now):
        b.port.data=f'YSTATE,{device_ms},10,100,0,0,1,0,{phase},-2147483648,1,NONE,{reason},0,0\n'.encode()
        b.tick(now)
    report(10000,0,'TARGET_STOP_COMMAND',10.)
    assert 'YDISARM' in sent
    report(10000,0,'DISABLED',10.05)  # Buffered old idle, not a stop ack.
    assert not b.config_sent
    report(10100,4,'DISABLED',10.1)
    assert not b.config_sent
    report(10350,0,'DISABLED',10.35)
    assert b.config_sent and sent[-1].startswith('YCFG,')


def planner():
    ik = InverseKinematicsSolver(dict(CFG['ik_solver_params'], joint_limits_deg=CFG['joint_limits_deg']))
    q = np.radians(CFG['startup']['demo_joints_deg'])
    pose = ik.forward_kinematics(q)
    return LateralArmPlanner(ik, CFG['y_stage_tracking'], pose[1]), q, pose


@pytest.mark.parametrize('delta', [-.1,-.05,0,.03,.05,.1])
def test_arm_x_goal_is_reached_with_fixed_yaw_and_reserved_limits(delta):
    p,q,pose = planner()
    plan = p.solve(pose[0]+delta,pose[2],q,world_y=pose[1]+.1,stage_bounds=(0.,.44))
    assert plan is not None
    actual = p.solver.forward_kinematics(plan['joints'])
    assert actual[0] == pytest.approx(pose[0]+delta,abs=1e-9)
    assert actual[1] == pytest.approx(plan['arm_y'],abs=1e-9)
    assert p.solver.wrap(actual[2]-pose[2]) == pytest.approx(0,abs=1e-9)
    assert np.all(plan['joints'] >= p.solver.limits[:,0]+p.margin)
    assert np.all(plan['joints'] <= p.solver.limits[:,1]-p.margin)


def test_depth_changes_do_not_extend_the_arm():
    p,q,pose = planner()
    plans = [p.solve(pose[0],pose[2],q,world_y=pose[1]+stage,stage_bounds=(0,.44))
             for stage in [.01,.1,.3]]
    for plan in plans:
        assert plan['arm_y_adjustment_m'] == 0
        assert plan['joints'] == pytest.approx(q)
    assert [plan['stage_goal_m'] for plan in plans] == pytest.approx([.01,.1,.3])
    assert p.solve(pose[0],pose[2],q,world_y=pose[1]+.45,stage_bounds=(0,.44)) is None


def test_unreachable_lateral_target_does_not_generate_motion():
    p,q,pose = planner()
    assert p.solve(1.,pose[2],q) is None
    assert p.solve(float('nan'),pose[2],q) is None


def test_exact_ik_includes_legacy_transverse_offset():
    ik = InverseKinematicsSolver(dict(CFG['ik_solver_params'], Link2=61.75,
                                    joint_limits_deg=CFG['joint_limits_deg']))
    q=np.radians([40,80,-30]); pose=ik.forward_kinematics(q)
    p=LateralArmPlanner(ik,CFG['y_stage_tracking'],pose[1])
    result=p.solve(pose[0],pose[2],q)
    assert result is not None
    assert result['joints'] == pytest.approx(q,abs=1e-10)


def make_z(**values):
    cfg=dict(CFG['z_tracking'],sim_initial_position_m=.2)
    cfg.update(values)
    backend=SimulatedZBackend(cfg)
    c=ConcurrentPixelZ(cfg,backend)
    c.state=backend.tick(0.)
    c.phase='IDLE'
    return c,backend


def test_z_moves_while_all_three_arm_joints_move():
    c,b=make_z()
    for i in range(8):
        t=i*.1
        c.observe_pixel(72,480,-1,1,100+t,t)
        c.step_parallel(t,100+t,[.1+i*.01,1.+i*.01,-.1-i*.02])
        assert not c.owns_xy
        assert c.phase != 'STOPPING_XY'
    assert b.position < .2
    assert c.diagnostics(100.8)['simultaneous_xyz'] is True


def test_z_image_loss_holds_then_requires_fresh_observations():
    c,b=make_z()
    c.observe_pixel(72,480,-1,1,100,0)
    c.step_parallel(0,100,[.1,1,-.1])
    c.step_parallel(.4,100.4,[.2,1.1,-.3])
    assert c.phase == 'OBSERVATION_HOLD' and not b.busy
    old=b.command_id
    old_travel=c.cycle_travel
    for i in range(1,3):
        t=.4+i*.1
        c.observe_pixel(72,480,-1,1,100+t,t)
        c.step_parallel(t,100+t,[.2,1.1,-.3])
        assert b.command_id == old
    t=.7
    c.observe_pixel(72,480,-1,1,100+t,t)
    c.step_parallel(t,100+t,[.2,1.1,-.3])
    assert b.command_id > old
    assert c.cycle_travel > old_travel  # An occlusion never renews the budget.


def test_z_inner_band_stops_without_uncommanded_xy_ownership():
    c,b=make_z()
    c.observe_pixel(72,480,-1,1,100,0)
    c.step_parallel(0,100,[.1,1,-.1])
    c.observe_pixel(10,480,-1,1,100.1,.1)
    c.step_parallel(.1,100.1,[.2,1.1,-.3])
    assert not b.busy
    assert c.phase == 'STOPPING_Z' and not c.owns_xy


def test_z_identity_change_and_explicit_stop_cannot_resume():
    for change in ('identity','stop'):
        c,b=make_z()
        c.observe_pixel(72,480,-1,1,100,0)
        c.step_parallel(0,100,[.1,1,-.1])
        if change=='identity':
            c.observe_pixel(72,480,-1,2,100.1,.1)
        else:
            c.stop_pending=True
        with pytest.raises(RuntimeError):
            c.step_parallel(.1,100.1,[.2,1.1,-.3])


def test_y_startup_uses_measured_home_completion(monkeypatch):
    clock=[0.]
    monkeypatch.setattr('time.monotonic',lambda:clock[0])
    cfg=validate_config(CFG['y_stage_tracking'])
    b=SimulatedBackend(cfg)
    c=YStageCoordinator(b,cfg,True)
    for i in range(100):
        clock[0]=i*.1
        c.poll(clock[0])
        ready=c.startup(clock[0])
        if ready:break
        assert not c.ready
    assert ready and c.state['homed'] and c.state['phase']==0
    assert c.state['position_pulses']==0
    c.command(.03,clock[0])
    assert b.target == round(.03/cfg['m_per_pulse'])
    c.hold('lost_image')
    assert b.target is None and b.direction==0


def test_y_fault_and_out_of_stroke_are_not_silently_cleared():
    cfg=validate_config(CFG['y_stage_tracking'])
    b=SimulatedBackend(cfg)
    c=YStageCoordinator(b,cfg,True)
    b.fault='NO_SPEED_PULSES'
    with pytest.raises(RuntimeError):c.poll(0)
    assert b.fault=='NO_SPEED_PULSES'
    b.fault='NONE';b.enabled=b.homed=True;c.phase='READY';c.poll(.1)
    with pytest.raises(RuntimeError):c.command(.45,.1)
