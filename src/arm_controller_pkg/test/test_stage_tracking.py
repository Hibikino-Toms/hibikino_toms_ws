"""Offline allocation, real FK, concurrent motion and stop semantics."""
from pathlib import Path
from types import SimpleNamespace
import json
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


@pytest.mark.parametrize('target_height, expected_z', [(-.07761, .005), (.182, .258), (.40, None)])
def test_coarse_alignment_checks_low_truss_from_z_minimum(target_height, expected_z):
    from unittest.mock import Mock
    from arm_controller_pkg.arm_controller_patrol_tracker import PatrolTracker

    target_config = dict(camera_to_end_effector=[[1., 0., 0., 0.], [0., 0., 1., 0.],
                                                [0., -1., 0., -.026], [0., 0., 0., 1.]],
                         camera_reference_yaw_deg=90., goal_yaw_deg=90.)
    solve = Mock(return_value=dict(arm_y=.3, stage_goal_m=.25))
    t = SimpleNamespace(
        mode='EXPLORE', samples=[], motion_issue=None, backend_active=False, tracking_ready=True,
        z_control=SimpleNamespace(cfg=dict(min_position_m=.005, max_position_m=.45)),
        stage_cfg=dict(goal_max_m=.43), planner=SimpleNamespace(solve=solve),
        solver=SimpleNamespace(lengths=[.2, .1, .2, .15],
                               forward_kinematics=lambda _: np.array([.0, .4, math.pi/2])),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**10)),
        get_logger=lambda: Mock(), measurement_stamp=10., last_measured_q=[.1, 1., -.1],
        stage_position=lambda: 0., config=dict(target=target_config),
        mission_cfg=dict(patrol=dict(status_timeout_sec=.8), scout_camera=dict(
            d405_standoff_xy_m=.25, d405_height_above_target_m=.05)),
    )
    PatrolTracker._enter(t, dict(mode='COARSE', session='run', cycle=1, request=5,
                                 target_source='d435', scout_target_world_m=[.04, .76, target_height]))
    if expected_z is None:
        assert 'outside configured range' in t.motion_issue
        solve.assert_not_called()
    else:
        assert t.motion_issue is None
        assert t.coarse_goal['z_m'] == pytest.approx(expected_z)
        assert t.coarse_goal['camera_goal_tracking_m'][2] == pytest.approx(expected_z - .026)
        solve.assert_called_once()


def test_d405_z_search_uses_only_one_bounded_z_target():
    from unittest.mock import Mock
    from arm_controller_pkg.arm_controller_patrol_tracker import PatrolTracker

    move = Mock(return_value=23)
    t = SimpleNamespace(
        d405_z_move_id=None, d405_z_move_started=None, stopped=False, arrived=False,
        samples=[], _hold_planar=Mock(), y_control=SimpleNamespace(ready=True),
        z_control=SimpleNamespace(cfg=dict(max_position_m=.4498, move_timeout_sec=30.),
                                  backend=SimpleNamespace(move=move)),
        mission_cfg=dict(scout_camera=dict(d405_z_search_speed_m_s=.02)),
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
    )
    z = dict(position_m=.222, command_id=22, busy=False)
    PatrolTracker._step_d405_z_search(t, [0., 1., 0.], z, 10.)
    move.assert_not_called()
    t.stopped = True
    PatrolTracker._step_d405_z_search(t, [0., 1., 0.], z, 10.1)
    assert not t.arrived and not t.stopped
    move.assert_called_once_with(.449, .02)
    PatrolTracker._step_d405_z_search(t, [0., 1., 0.],
                                     dict(z, position_m=.449, command_id=23), 22.)
    assert not t.arrived
    t.stopped = True
    PatrolTracker._step_d405_z_search(t, [0., 1., 0.],
                                     dict(z, position_m=.449, command_id=23), 22.5)
    assert t.arrived
    move.assert_called_once_with(.449, .02)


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


@pytest.mark.parametrize("stopped_pulses", [855, 865, 866])
def test_grab_y_waits_for_stop_before_finishing_or_retrying(stopped_pulses):
    from arm_controller_pkg.arm_controller_grab_tracker import GrabTracker

    cfg = validate_config(CFG["y_stage_tracking"])
    sent = []
    stage = YStageCoordinator(SimpleNamespace(configured=True, send=sent.append), cfg, False)
    stage.phase = "READY"
    node = SimpleNamespace(
        y_control=stage, grab_y_stop_fence=None, grab_y_motion_active=True,
        grab_y=531 * cfg["m_per_pulse"],
    )
    target = 852 * cfg["m_per_pulse"]
    tolerance = max(cfg["tolerance_pulses"], cfg["brake_pulses"])

    def tick(stamp, pulses, phase, reason):
        stage.state = dict(
            enabled=True, homed=True, fault="NONE", phase=phase,
            direction=int(phase == 1), reason=reason, received=stamp,
            device_stamp_ms=round(stamp * 1000), position_pulses=pulses,
        )
        return GrabTracker._grab_y_pending(
            node, target, pulses * cfg["m_per_pulse"], tolerance, stamp,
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
    if abs(stopped_pulses - 852) <= tolerance:
        assert not still_pending
        assert not node.grab_y_motion_active
        assert node.grab_y == pytest.approx(stopped_pulses * cfg["m_per_pulse"])
        assert not tick(11.0, stopped_pulses, 0, "STOP_REQUESTED")
        assert sent == ["YSTOP"]
    else:
        assert still_pending
        assert len(sent) == 2 and sent[-1].startswith("YGOAL,")


def test_grab_staging_drives_all_endpoints_before_any_arrival(monkeypatch):
    from arm_controller_pkg import arm_controller_grab_tracker as grab

    now = 10.0
    monkeypatch.setattr(grab.time, "monotonic", lambda: now)
    requested = []
    identity = dict(session="run", cycle=1, request=2, tracker_boot="boot")
    command = dict(identity, token="staging", purpose="entry_staging",
                   joints=[0.1, 0.2, -0.3], y_m=0.15, z_m=0.17)
    z_state = dict(homed=True, busy=False, fault="NONE", command_id=4)
    reported = []
    node = SimpleNamespace(
        request=(dict(identity, mode="GRAB"), now), applied=("run", 1, 2),
        grab_command=(command, now), grab_token=None, grab_done=False, motion=None,
        solver=SimpleNamespace(limits=np.array([[-1., 1.]] * 3), forward_kinematics=np.asarray),
        mc=dict(command_lease_sec=1.0, joint_arrival_rad=0.02),
        stage_cfg=dict(tolerance_pulses=3, brake_pulses=3, m_per_pulse=0.001),
        activation_failed=False, tracking_ready=True, hard_stop_requested=False,
        backend=SimpleNamespace(read_joints=lambda: [0., 0., 0.]),
        y_control=SimpleNamespace(ready=True, poll=lambda _: None,
                                  state=dict(direction=1, phase=1)),
        z_control=SimpleNamespace(
            state=z_state, cfg=dict(speed_m_s=0.02),
            backend=SimpleNamespace(tick=lambda _: z_state,
                                    move=lambda z, speed: requested.append(("z", z)) or 5),
        ),
        stage_position=lambda: 0.12, current_z=lambda: 0.12,
        send_command=lambda q: requested.append(("arm", q)),
        _grab_y_pending=lambda *args: requested.append(("y", args[0])) or True,
        _measure_stop=lambda *args: None, _joint_limit_recovery_tick=lambda _: False,
        stopped=False, grab_error=None, grab_y=0.12, diag={}, last_command=[0.] * 3,
        get_parameter=lambda name: SimpleNamespace(
            value=120.0 if name == "grab_segment_timeout_sec" else 1.0),
        publish_actual=lambda _: None, owner="run",
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**10)),
        grab_pub=SimpleNamespace(publish=lambda msg: reported.append(json.loads(msg.data))),
        _fault=lambda reason: pytest.fail(reason),
    )
    GrabTracker = grab.GrabTracker
    GrabTracker._control_tick(node)
    assert requested == [("y", 0.15), ("z", 0.17), ("arm", [0., 0., 0.])]
    assert reported[-1]["phase"] == "XYZ_MOVING"
    assert not reported[-1]["done"]
    node.motion = SimpleNamespace(step=lambda q, stamp: (command["joints"], True))
    node.stopped = True
    node._grab_y_pending = lambda *args: False
    GrabTracker._control_tick(node)
    assert not reported[-1]["done"]  # The Z controller still reports the old position.
    z_state.update(command_id=5)
    node.current_z = lambda: command["z_m"]
    GrabTracker._control_tick(node)
    assert reported[-1]["done"]


@pytest.mark.parametrize("order", ["parallel", "before", "after"])
def test_grab_view_arm_and_y_follow_certified_order(monkeypatch, order):
    from std_msgs.msg import String
    from arm_controller_pkg import arm_controller_grab_tracker as grab

    now = 10.0
    monkeypatch.setattr(grab.time, "monotonic", lambda: now)
    calls, states = [], []
    identity = dict(session="run", cycle=1, request=2, tracker_boot="boot")
    command = dict(identity, stamp=now, token="view", purpose="view", z_m=.17,
                   joints=[.02, 0., 0.], joint_path=[[0., 0., 0.], [.02, 0., 0.]],
                   y_m=.18, view_y_start_m=.20, view_y_order=order)
    z_state = dict(homed=True, busy=False, fault="NONE")
    measured_q = [0.] * 3
    stage_y = .20
    node = SimpleNamespace(
        request=(dict(identity, mode="GRAB"), now), mode="GRAB", applied=("run", 1, 2),
        grab_token=None, grab_done=False, motion=None, grab_error=None, grab_y=.20,
        hard_stop_requested=False, activation_failed=False, tracking_ready=True,
        solver=SimpleNamespace(limits=np.array([[-1., 1.]] * 3), forward_kinematics=np.asarray),
        mc=dict(command_lease_sec=1.0, joint_arrival_rad=.01, stop_window_sec=.5),
        stage_cfg=dict(goal_max_m=.44, tolerance_pulses=3, brake_pulses=3),
        y_control=SimpleNamespace(ready=True, poll=lambda _: None, state=dict(direction=0, phase=0),
                                  hold=lambda _: calls.append("y_stop")),
        z_control=SimpleNamespace(state=z_state, cfg=dict(min_position_m=.005, max_position_m=.44),
                                  backend=SimpleNamespace(tick=lambda _: z_state)),
        backend=SimpleNamespace(read_joints=lambda: measured_q), stage_position=lambda: stage_y,
        current_z=lambda: .17, stopped=True, last_command=[0.] * 3, diag={}, owner="run",
        send_command=lambda q: calls.append("arm"),
        _measure_stop=lambda *args: None, _joint_limit_recovery_tick=lambda _: False,
        get_parameter=lambda name: SimpleNamespace(value=120. if name == "grab_segment_timeout_sec" else 1.),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=round(now * 1e9))),
        publish_actual=lambda _: None, grab_pub=SimpleNamespace(publish=lambda s: states.append(json.loads(s.data))),
        get_logger=lambda: SimpleNamespace(info=lambda _: None), _fault=lambda reason: pytest.fail(reason),
    )
    node._hold_planar = lambda *args: grab.GrabTracker._hold_planar(node, *args)
    node._hold_arm_joints = lambda *args: grab.GrabTracker._hold_arm_joints(node, *args)
    node._grab_y_pending = lambda *args: (
        calls.append("y") or stage_y != .18 or node.y_control.state["phase"] != 0
    )
    grab.GrabTracker.receive_grab(node, String(data=json.dumps(command)))
    grab.GrabTracker._control_tick(node)
    expected = {"parallel": ["y", "arm"], "before": ["y", "arm"], "after": ["arm"]}
    assert calls == expected[order]
    assert not states[-1]["done"]
    if order == "before":
        # Holding Q1-Q3 must leave Y's reversal wait and firmware stop fence alone.
        for _ in range(50):
            now += .1
            node.request = (node.request[0], now)
            node.grab_command = (node.grab_command[0], now)
            grab.GrabTracker._control_tick(node)
        assert calls[2:] == ["y"] * 50
        assert states[-1]["phase"] == "VIEW_Y_MOVING"
        stage_y = .18
        node.y_control.state["phase"] = 4
        grab.GrabTracker._control_tick(node)
        assert calls[-1] == "y" and states[-1]["phase"] == "VIEW_Y_MOVING"
        node.y_control.state["phase"] = 0
        grab.GrabTracker._control_tick(node)
        assert calls[-2:] == ["y", "arm"]
        assert states[-1]["phase"] == "XY_MOVING"
    for _ in range(12):
        now += .1
        measured_q = node.last_command
        node.request = (node.request[0], now)
        node.grab_command = (node.grab_command[0], now)
        grab.GrabTracker._control_tick(node)
    if order != "before":
        assert calls.count("y") > 0 and not states[-1]["done"]
        stage_y = .18
        grab.GrabTracker._control_tick(node)
    assert states[-1]["done"]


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


@pytest.mark.parametrize(('fruit_id','expected_group'), [(None, 4), (10, 7)])
def test_z_handover_preserves_truss_budget_and_accepts_authorized_fruit(fruit_id, expected_group):
    from unittest.mock import Mock
    from arm_controller_pkg.arm_controller_patrol_tracker import PatrolTracker

    z_control, _ = make_z()
    tracker = SimpleNamespace(
        mode='HOLD', z_control=z_control, backend_active=True, mc={}, motion_issue=None,
        samples=[], get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100_000_000_000)),
        y_control=SimpleNamespace(hold=Mock(), backend=SimpleNamespace(send=Mock())),
        paused_z_budget=dict(session='test', cycle=1, travel=.031, track_id=4, elapsed=1.2),
    )
    PatrolTracker._enter(tracker, dict(mode='APPROACH', session='test', cycle=1, request=9,
                                     target_id=expected_group, target_fruit_id=fruit_id))
    controller = tracker.z_control
    assert controller.active_track_id == expected_group
    assert controller.cycle_travel == .031 and controller.phase == 'OBSERVATION_HOLD'
    controller.observe_pixel(72, 480, -1, expected_group, 101., 10.)
    assert not controller.stop_pending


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
