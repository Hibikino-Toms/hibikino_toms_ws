"""Specific regressions for geometry, observation validity and shared bus limits."""

from pathlib import Path
from types import SimpleNamespace
import json
import math
import struct
import time
import numpy as np
import pytest
import yaml
from vision_pkg.grab.geometry import FingerGeometry, fit_fruit
from vision_pkg.grab.planner import tool_rotation
from ee_grab_pkg.transport import DEFAULT_LIMITS_DEG, SharedDxlServer

ROOT = Path(__file__).resolve().parents[3]


def test_previous_truss_result_is_rejected_while_grab_handover_is_pending():
    from std_msgs.msg import String
    from vision_pkg.grab.node import GrabHarvest
    from vision_pkg.grab.supervisor import GrabSupervisor

    published = []
    worker = GrabHarvest.__new__(GrabHarvest)
    worker.session_token = ("run", 3, 24)
    worker.approach_scene = ("run", 4)
    worker.seen_safe_state = True
    worker.phase, worker.reason = "TRUSS_SKIPPED", "previous truss exhausted"
    worker.boot_id, worker.started = "grab-boot", 0.0
    worker.frame = worker.selected = worker.front_reference = worker.plan = worker.ee = None
    worker.truss_center_world = worker.retreat_motion = worker._async_job_kind = None
    worker.fruit_count = worker.entry_count_truss = worker.index = 2
    worker.entry_status, worker.entry_using_saved_route = "", False
    worker.grasp_confidence = "unconfirmed"
    worker.deferred_fruits_by_view = {}
    worker.set_search_view(0)
    worker.view_angles_tried = set()
    worker._timing_steps = {}
    worker.cfg = {"front_truss": {"enabled": False}}
    worker.clear_entry_preview = lambda: None
    worker.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_000))
    worker.get_parameter = lambda name: SimpleNamespace(value="tracking_base")
    worker.pub = SimpleNamespace(publish=published.append)

    supervisor = GrabSupervisor.__new__(GrabSupervisor)
    supervisor.state, supervisor.session, supervisor.cycle, supervisor.request_id = "GRABBING", "run", 4, 29
    supervisor.grab_boot, supervisor.grab_result = "grab-boot", None
    supervisor.ros_time = lambda: 10.0

    tracker = dict(mode="HOLD", request=28, measurement_stamp=10.0, stopped=True,
                   joints=[0.4, 1.2, -0.1], y_m=0.13, z_m=0.24)
    current = dict(stamp=10.0, session="run", cycle=4, request=29, state="GRABBING", tracker=tracker)
    worker.handover(String(data=json.dumps(current)))
    worker.publish_state(10.0)
    previous = json.loads(published[-1].data)
    assert (previous["cycle"], previous["request"], previous["phase"]) == (3, 24, "TRUSS_SKIPPED")
    supervisor.receive_grab(published[-1])
    assert supervisor.grab_result is None

    tracker.update(mode="GRAB", request=29)
    worker.handover(String(data=json.dumps(current)))
    worker.publish_state(10.0)
    supervisor.receive_grab(published[-1])
    accepted = supervisor.grab_result[0]
    assert (accepted["cycle"], accepted["request"], accepted["phase"]) == (4, 29, "OBSERVE")


def test_grab_supervisor_detects_restart_from_heartbeat_without_result_token():
    from std_msgs.msg import String
    from vision_pkg.grab.supervisor import GrabSupervisor

    supervisor = GrabSupervisor.__new__(GrabSupervisor)
    supervisor.state, supervisor.grab_boot = "GRABBING", "grab-boot"
    supervisor.ros_time = lambda: 10.0
    recoveries = []
    supervisor.recover_grab = recoveries.append

    supervisor.receive_grab_health(String(data=json.dumps(
        dict(stamp=10.0, boot_id="restarted", phase="WAIT_HANDOVER", session=None, cycle=None, request=None)
    )))
    assert recoveries == ["grab process restarted"]


@pytest.mark.parametrize("purpose", ["entry_z", "entry_staging"])
def test_entry_rechecks_only_frames_captured_after_measured_staging_stop(purpose):
    from vision_pkg.grab.node import GrabHarvest

    jobs = []
    node = SimpleNamespace(
        arm_command={"purpose": purpose, "token": "z"},
        motion={"stamp": 15.0},
        control={"tracker": {"joints": [0., 1., 0.], "y_m": 0.1, "z_m": 0.15}},
        path_progress=lambda: None, arm_done=lambda: False, ee_done=lambda: True,
        entry_pending=False, entry_using_saved_route=False, entry_z_verified=False,
        entry_z_before_grasp_correction=None,
        frame=SimpleNamespace(stamp=14.9), last_processed=1.0, last_adapt_stamp=None,
        entry_job=None, entry_candidate=None, plan={}, selected_world=[0., 0., 0.2],
        ee={"degrees": [180.] * 3, "measurement_stamp": 15.04}, fruit_reference=None,
        cfg={"maximum_observation_age_sec": 0.6},
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
        planning_frame=lambda: node.frame,
        submit=lambda *args: jobs.append(args),
    )
    GrabHarvest.advance_entry(node, 1.0)
    assert not node.entry_pending and not jobs
    node.arm_done = lambda: True
    if purpose == "entry_staging":
        node.ee_done = lambda: False
        GrabHarvest.advance_entry(node, 1.05)
        assert not node.entry_pending and not jobs
        node.ee_done = lambda: True
    GrabHarvest.advance_entry(node, 1.1)
    expected_stop = 15.04 if purpose == "entry_staging" else 15.0
    assert node.entry_pending and node.entry_stop_stamp == expected_stop and not jobs
    node.frame.stamp = expected_stop + 0.01
    GrabHarvest.advance_entry(node, 1.2)
    assert jobs[0][0] == "entry" and jobs[0][-2] is True
    assert jobs[0][4]["z_m"] == 0.15


def test_entry_retraces_early_only_for_observed_loss_after_xy_stop():
    from vision_pkg.grab.node import GrabHarvest

    reacquire = []
    now = 20.0
    node = SimpleNamespace(
        control={"tracker": {}}, arm_command={"purpose": "entry_xy", "pause": True, "token": "xy"},
        motion={"phase": "XY_PAUSED", "stamp": 100.0, "waypoint_fraction": 0.0},
        arm_done=lambda: True,
        path_progress=lambda: None, entry_using_saved_route=False, entry_pending=False,
        entry_job=None, frame=None, selected_world=[0., 0., .2],
        cfg=dict(entry_confirmed_loss_sec=1., entry_reobserve_timeout_sec=3.),
        begin_entry_replan_return=lambda centre, reason: reacquire.append(reason),
        receive_entry_matches=lambda *args: None,
        worker_result=lambda job: None, _entry_association_event=None,
    )
    GrabHarvest.advance_entry(node, now)
    for stamp in (99.9, 100.1, 100.5, 100.8, 101.2):
        node.entry_job = SimpleNamespace(done=lambda: True)
        node.entry_job_origin = {"token": "xy"}
        node._entry_association_event = {"capture_stamp": stamp}
        GrabHarvest.advance_entry(node, now + max(0., stamp - 100.0))
        if stamp < 101.2:
            assert not reacquire
    assert reacquire == ["same fruit could not be confirmed after XY stop"]


@pytest.mark.parametrize("roll,expected", [(180., 210.), (255., 225.)])
@pytest.mark.parametrize("lead", [10.0, None])
def test_grasp_twist_starts_pull_at_configured_milestone(roll, expected, lead):
    from vision_pkg.grab.node import GrabHarvest

    calls = []
    hold = SimpleNamespace(
        cfg={"grasp_twist_deg": 30., "grasp_twist_before_pull_deg": lead},
        ee={"degrees": [roll, 193., 168.], "roll_limits_deg": [90., 270.],
            "token": "grasp-token"},
        ee_arrival_deg=1., ee_command={"token": "grasp-token", "op": "grasp",
                                     "degrees": [roll, 200., 160.]},
        arm_done=lambda: True, ee_done=lambda: False, retreat_motion={},
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
        change=lambda phase, _: calls.append(phase),
        start_grasp_retreat=lambda confirmed: calls.append(confirmed),
        phase="TWISTING",
    )
    import time
    hold.ee_received = time.monotonic()
    hold.update_grasp_twist = lambda: GrabHarvest.update_grasp_twist(hold)
    hold.start_calyx_bend = lambda: GrabHarvest.start_calyx_bend(hold)
    hold.finish_calyx_bend = lambda: GrabHarvest.finish_calyx_bend(hold)

    GrabHarvest.start_grasp_twist(hold)
    assert hold.ee_command == {"token": "grasp-token", "op": "grasp",
                               "degrees": [expected, 200., 160.]}
    GrabHarvest.advance_grasp_twist(hold)
    assert calls == ["TWISTING"]
    hold.ee["degrees"][0] += math.copysign(10., expected - roll)
    GrabHarvest.advance_grasp_twist(hold)
    if lead is None:
        assert calls == ["TWISTING"]
        hold.ee["degrees"][0] = expected
        GrabHarvest.advance_grasp_twist(hold)
        assert calls == ["TWISTING"]  # The angle has arrived but has not settled.
        hold.ee_done = lambda: True
        GrabHarvest.advance_grasp_twist(hold)
    assert calls == ["TWISTING", True]
    assert hold.retreat_motion["twist"]["pull_start_deg"] == hold.ee["degrees"][0]
    assert hold.retreat_motion["twist"]["reached"] == (lead is None)


@pytest.mark.parametrize(("z", "neighbour", "expected"), [
    (.200, None, .012),
    (.445, None, .005),
    (.448, None, None),
    (.200, [0.0, 0.10, .230], None),
])
def test_calyx_lift_respects_upper_limit_and_neighbour(geometry, z, neighbour, expected):
    from scipy.spatial import cKDTree
    from vision_pkg.grab.planner import plan_calyx_lift

    tree = None if neighbour is None else cKDTree([neighbour])
    sources = [] if neighbour is None else [{"class_name": "tomato"}]
    frame = SimpleNamespace(metadata={"tomato_sweep": (tree, sources, [])})
    solver = SimpleNamespace(lengths=[.18, 0., .18, 0.], forward_kinematics=np.asarray)
    robot = dict(target={"camera_reference_yaw_deg": 0.}, z_tracking={"max_position_m": .45})
    cfg = dict(grasp_calyx_lift_m=.012, grasp_twist_deg=60., grasp_close_degrees=[190., 170.],
               clearance_margin_m=.003, position_uncertainty_m=.003, j3_to_horn_m=[0., 0., 0.])
    fruit = dict(centre_world=[0., .10, z], sphere_radius_m=.024, diameter_m=.046)
    plan = plan_calyx_lift(frame, [0., 0., 0.], 0., z, [210., 170., 190.], [90., 270.],
                           fruit, solver, geometry, robot, cfg)
    if expected is None:
        assert "lift_m" not in plan
    else:
        assert plan["lift_m"] == pytest.approx(expected)
        assert plan["target_roll_deg"] == 270.


def test_calyx_lift_excludes_only_a_uniquely_matching_fruit_surface():
    from vision_pkg.grab.geometry import TomatoObstacles

    obstacles = TomatoObstacles({})
    angles = np.linspace(0., 2. * math.pi, 12, endpoint=False)
    surface = .030 * np.column_stack((np.cos(angles), np.sin(angles), np.zeros_like(angles)))
    fruits = [(1, "tomato", surface), (2, "tomato", surface + [0., 0., .060]),
              (3, "peduncle", surface)]
    obstacles.views = [(1., np.eye(4), fruits)]
    target = dict(centre_world=[0., 0., 0.], diameter_m=.04, capture_stamp=0., detection_index=0)

    _, sources, excluded = obstacles.for_target(target, surface_radius_m=.03)
    assert excluded == [{"capture_stamp": 1., "detection_index": 1}]
    assert {source["detection_index"] for source in sources} == {2, 3}

    fruits.append((4, "tomato", surface.copy()))
    _, sources, excluded = obstacles.for_target(target, surface_radius_m=.03)
    assert not excluded
    assert {source["detection_index"] for source in sources} == {1, 2, 3, 4}


@pytest.mark.parametrize("drift", [False, True])
def test_calyx_lift_holds_xy_and_reuses_measured_stopped_z_for_retreat(drift):
    from vision_pkg.grab.node import GrabHarvest

    calls = []
    bend = dict(lift_m=.012, start_z_m=.2, start_y_m=.1, target_roll_deg=270.,
                joints=[1., .5, -.2], finger_limits_deg=[[170., 170.], [190., 190.]])
    tracker = dict(joints=bend["joints"], y_m=.106 if drift else .1, z_m=.2)
    node = SimpleNamespace(
        phase="TWISTING", control={"tracker": tracker}, ee={"degrees": [270., 181., 173.]},
        ee_arrival_deg=1., retreat_motion={"calyx_bend": bend}, pull_waypoint={"z_m": .2},
        q1_waypoint={"z_m": .2}, get_logger=lambda: SimpleNamespace(info=lambda _: None),
        arm_move=lambda waypoint, purpose: calls.append((waypoint, purpose)),
        start_grasp_retreat=lambda confirmed: calls.append(confirmed), update_grasp_twist=lambda: True,
    )
    node.change = lambda phase, _: setattr(node, "phase", phase)
    node.finish_calyx_bend = lambda: GrabHarvest.finish_calyx_bend(node)

    GrabHarvest.start_calyx_bend(node)
    if drift:
        assert calls == [True]
        assert bend["execution"] == "grasp pose differs from precheck"
        assert node.pull_waypoint["z_m"] == .2
        return
    assert calls == [({"joints": tracker["joints"], "z_m": pytest.approx(.212)}, "entry_z")]
    assert node.phase == "CALYX_BENDING"
    node.motion = {"z_m": .211}
    GrabHarvest.finish_calyx_bend(node)
    assert calls[-1] is True
    assert node.pull_waypoint["z_m"] == node.q1_waypoint["z_m"] == .211
    assert bend["measured_m"] == pytest.approx(.011)


def test_parallel_staging_checks_intermediate_height_and_keeps_insertion_for_later():
    from scipy.spatial import cKDTree
    from vision_pkg.grab.planner import plan_entry_staging

    solver = SimpleNamespace(
        lengths=[0.18, 0.0, 0.18, 0.0], forward_kinematics=np.asarray,
        solve_tracking=lambda pose, _: SimpleNamespace(success=True, joints=np.asarray(pose)),
    )
    geometry = SimpleNamespace(
        points=lambda _: np.array([[-0.015, .05, 0.], [.015, .05, 0.]]),
        tip_size=np.array([.001, .003, .001]), length=.07,
    )
    frame = SimpleNamespace(metadata={})
    cfg = dict(parallel_entry_staging_m=.025, clearance_margin_m=.001,
               j3_to_horn_m=[0., 0., 0.])
    robot = dict(target={"camera_reference_yaw_deg": 0.},
                 y_stage_tracking=dict(max_position_m=.45, upper_margin_m=.01))
    plan = dict(degrees=[195., 165., 195.], waypoints=[
        dict(joints=[0., 0., 0.], z_m=.25),
        dict(joints=[0., .02, 0.], z_m=.25),
        dict(joints=[0., .09, 0.], z_m=.25),
    ])

    def stage(obstacle):
        frame.metadata["tomato_sweep"] = (cKDTree([obstacle]), [], [])
        return plan_entry_staging(frame, [0.] * 3, .20, .20, [180.] * 3,
                                  plan, solver, geometry, robot, cfg)

    staging = stage([0., .45, .25])
    assert staging["y_m"] == pytest.approx(.21)
    assert staging["joints"] == pytest.approx([0., .01, 0.])
    assert staging["z_m"] == .25
    assert stage([.015, .266, .225])["joints"] == [0., 0., 0.]  # Z and EE still fit.
    assert stage([.015, .25, .225]) is None


@pytest.fixture
def geometry():
    cfg = yaml.safe_load((ROOT / "src/vision_pkg/config/grab_harvest.yaml").read_text())
    return FingerGeometry(cfg)


@pytest.mark.parametrize("diameter", [0.030, 0.040, 0.050, 0.060, 0.070])
def test_direct_drive_tip_gap(geometry, diameter):
    angles, gap = geometry.opening(diameter)
    assert 90 <= angles[1] <= 192 and 168 <= angles[2] <= 270
    assert gap >= diameter + 0.005
    assert geometry.gap(192, 168, geometry.depth) < diameter


def test_curved_finger_opening_uses_fingertip_width():
    cfg = yaml.safe_load((ROOT / "src/vision_pkg/config/vision_grab_harvest.yaml").read_text())["harvest"]
    geometry = FingerGeometry(cfg)
    assert cfg["entry_use_grasp_depth_gap"] is False
    angles, gap = geometry.opening(.035)
    assert gap >= .035 + cfg["opening_margin_m"]
    assert gap == pytest.approx(geometry.tip_kinematics.gap(*angles[1:]))
    assert geometry.gap(angles[1], angles[2], .03) == pytest.approx(gap)


def test_roll_direction(geometry):
    from vision_pkg.grab.geometry import rotation_y

    # Viewed from camera towards tip (+Y), reducing raw roll turns right to up.
    point = rotation_y(math.radians(170 - 180)) @ np.array([1.0, 0, 0])
    assert point[2] > 0


def test_stem_between_open_fingers_survives_missed_detection(geometry):
    from scipy.spatial import cKDTree
    from vision_pkg.grab.geometry import TomatoObstacles, collision_check, stem_in_grasp

    obstacles = TomatoObstacles(dict(fusion_window_sec=3.0, max_views=8))
    stem = np.array([[0.0, 0.055, 0.0]])
    mask = np.ones((1, 1), dtype=bool)
    frame = SimpleNamespace(
        stamp=1.0, t_map_camera=np.eye(4), metadata={},
        detections=[dict(class_name="main-stem", mask=mask)], points=lambda **_: stem,
    )
    obstacles.add(frame)
    frame.stamp, frame.detections = 8.0, []
    obstacles.add(frame)
    frame.metadata["grasp_stems"] = obstacles.stems(frame.stamp, 10.0)
    source, points = frame.metadata["grasp_stems"][0]
    frame.metadata["tomato_sweep"] = cKDTree(points), [source], []
    angles, _ = geometry.opening(0.050)
    cfg = dict(geometry.cfg, entry_check_finger_shafts=True)
    assert collision_check(frame, geometry, np.eye(4), angles, cfg)[0]
    hit = stem_in_grasp(frame, geometry, np.eye(4), angles, cfg)
    assert hit["obstacle"]["capture_stamp"] == 1.0
    disabled = dict(cfg, entry_check_finger_shafts=False)
    assert stem_in_grasp(frame, geometry, np.eye(4), angles, disabled) is None
    outside = np.eye(4)
    outside[2, 3] = 0.03
    assert stem_in_grasp(frame, geometry, outside, angles, cfg) is None
    assert not obstacles.stems(11.01, 10.0)

    red = dict(source, class_name="peduncle", fruit_coloured=True)
    frame.metadata["grasp_stems"] = [(red, stem)]
    sphere = dict(target_centre=[0.0, 0.055, 0.025], target_radius=0.025)
    assert stem_in_grasp(frame, geometry, np.eye(4), angles, cfg, **sphere) is None
    assert stem_in_grasp(frame, geometry, np.eye(4), angles, cfg,
                         **dict(sphere, target_centre=[0., .055, .06])) is not None
    frame.metadata["grasp_stems"] = [(source, stem)]
    assert stem_in_grasp(frame, geometry, np.eye(4), angles, cfg, **sphere) is not None


@pytest.mark.parametrize("margin", [0.0, 0.001])
def test_shallow_tip_contact_is_permitted_only_during_entry(geometry, margin):
    from scipy.spatial import cKDTree
    from vision_pkg.grab.geometry import collision_check

    cfg = dict(geometry.cfg, finger_tip_box_m=[.003, .005, .005],
               clearance_margin_m=margin, entry_tip_contact_allowance_m=.001)
    geometry = FingerGeometry(cfg)
    angles = [180.] * 3
    tip, rotation = next(geometry.tip_poses(angles))
    frame = SimpleNamespace(metadata={})
    def check(point, entry):
        frame.metadata["tomato_sweep"] = cKDTree([point]), [{"class_name": "peduncle"}], []
        return collision_check(frame, geometry, np.eye(4), angles, cfg, allow_tip_contact=entry)[0]
    grazing = tip + rotation @ [.0012, 0., 0.]
    assert check(grazing, True)
    assert not check(grazing, False)
    assert not check(tip, True)
    outside = tip + rotation @ [.00175, 0., 0.]
    assert check(outside, False) == (margin == 0.0)


@pytest.mark.parametrize("obstacle", ["tomato", "peduncle"])
def test_entry_rejects_obstacle_that_clears_tip_but_hits_shaft(geometry, obstacle):
    from scipy.spatial import cKDTree
    from vision_pkg.grab.geometry import collision_check

    angles = [150., 175., 185.]
    tip, _ = next(geometry.tip_poses(angles))
    point = tip * .5 + np.array([geometry.half_spacing, 0., 0.]) * .5
    frame = SimpleNamespace(metadata={
        "tomato_sweep": (cKDTree([point]), [{"class_name": obstacle}], []),
    })
    cfg = dict(geometry.cfg, entry_check_finger_shafts=True)
    assert collision_check(frame, geometry, np.eye(4), angles, cfg)[0]
    assert collision_check(frame, geometry, np.eye(4), angles, cfg, path="entry")[:2] == (
        False, "occupied_finger_shaft",
    )


def test_closing_checks_non_target_fruit_between_fingers(geometry):
    from scipy.spatial import cKDTree
    from vision_pkg.grab.geometry import stem_in_grasp

    sources = [{"class_name": "tomato", "detection_index": 2}]
    frame = SimpleNamespace(metadata={"tomato_sweep": (cKDTree([[0., .04, 0.]]), sources, [])})
    angles, _ = geometry.opening(.050)
    assert stem_in_grasp(frame, geometry, np.eye(4), angles, geometry.cfg) is None
    hit = stem_in_grasp(frame, geometry, np.eye(4), angles, geometry.cfg, include_neighbours=True)
    assert hit["obstacle"]["detection_index"] == 2


@pytest.mark.parametrize("stem", [None, {"obstacle": {"class_name": "peduncle"}},
                                  {"obstacle": {"class_name": "tomato"}}])
def test_close_requires_clear_stem_result(stem):
    from concurrent.futures import Future
    from vision_pkg.grab.node import GrabHarvest

    job = Future()
    job.set_result(dict(stem=stem, capture_stamp=9.9))
    commands = []
    node = SimpleNamespace(
        sweep_job=job,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_000)),
        worker_result=lambda future: future.result(),
        ee_move=lambda *args: commands.append(args),
        change=lambda phase, _: commands.append(phase),
        plan=dict(degrees=[180., 170., 190.]),
        cfg=dict(maximum_observation_age_sec=0.6, grasp_close_degrees=[190., 170.]),
        reject_grasp_clearance=commands.append,
    )
    node.start_grasp = lambda **kwargs: GrabHarvest.start_grasp(node, **kwargs)
    GrabHarvest.advance_grasp_clearance(node, 10.)
    if stem is None:
        assert commands == [("grasp", [180., 190., 170.]), "GRASPING"]
    elif stem["obstacle"]["class_name"] == "peduncle":
        assert commands == ["stem_in_grasp: peduncle"]
    else:
        assert commands == ["neighbour_in_grasp: tomato"]


@pytest.mark.parametrize("confirmed", [False, True])
def test_retreat_precheck_closes_directly_after_measured_grasp_confirmation(confirmed):
    from vision_pkg.grab.node import GrabHarvest

    commands = []
    node = SimpleNamespace(
        entry_grasp_confirmed=confirmed, entry_final_adjustment=False,
        plan={"degrees": [225., 183., 177.]},
        cfg={"grasp_close_degrees": [190., 170.]},
        ee_move=lambda *args: commands.append(args),
        change=lambda phase, reason: commands.append(phase),
        wait_for_grasp_clearance=lambda stamp: commands.append(("observe", stamp)),
    )
    node.start_grasp = lambda **kwargs: GrabHarvest.start_grasp(node, **kwargs)
    GrabHarvest.grasp_after_retreat_precheck(node, 10.)
    assert commands == ([("grasp", [225., 190., 170.]), "GRASPING"] if confirmed
                        else [("observe", 10.)])


def test_short_final_adjustment_closes_after_motion_done_without_another_image():
    from vision_pkg.grab.node import GrabHarvest

    commands = []
    done = False
    waypoint = dict(joints=[0.2, 1.0, 0.3], z_m=.364)
    result = dict(route=[waypoint], path_status="updated", opening_error=None,
                  degrees=[225., 178., 182.], gap_m=.050, diameter_m=.044,
                  fruit_reference=dict(unmasked_surface=True, capture_stamp=9.9), centre=[.10, .49, .24])
    tracker = dict(joints=[0.1, 1.0, 0.3])
    node = SimpleNamespace(
        route=[], index=0, ee=dict(degrees=result["degrees"]), plan={}, ee_arrival_deg=1.,
        cfg={"grasp_close_degrees": [200., 160.], "entry_continue_after_segment": 6},
        frame=None, control={"tracker": tracker}, arm_command={"purpose": "entry_xy"},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**10)),
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
        ee_done=lambda: True, arm_done=lambda: done, path_progress=lambda: None,
        entry_start_matches=lambda *_: True, entry_grasp_confirmed=False,
        arm_follow_path=lambda *_: SimpleNamespace(intervals=[1], segment_samples=lambda _: []),
        finish_entry=lambda: commands.append("retreat precheck"),
        start_grasp=lambda: commands.append("close fingers"),
        wait_for_grasp_clearance=lambda _: pytest.fail("unexpected second observation"),
    )
    GrabHarvest.reset_entry_visibility(node)
    assert GrabHarvest.accept_staged_entry(node, result, tracker, tracker, 10.)
    GrabHarvest.advance_entry(node, 10.1)
    assert commands == []

    done = True
    GrabHarvest.advance_entry(node, 10.5)
    assert commands == ["retreat precheck"]
    GrabHarvest.grasp_after_retreat_precheck(node, 10.6)
    assert commands == ["retreat precheck", "close fingers"]
    GrabHarvest.reset_entry_visibility(node)
    assert not node.entry_final_adjustment


@pytest.mark.parametrize("recovery", [False, True])
def test_fresh_confirmed_grasp_skips_neighbour_and_stem_guard(monkeypatch, recovery):
    from vision_pkg.grab import worker

    ctx = worker.PlanningContext.__new__(worker.PlanningContext)
    ctx.scene, ctx.evidence, ctx.solver = 1, None, None
    ctx.robot, ctx.cfg = {"target": {}}, {"entry_check_finger_shafts": True}
    ctx.tomato_obstacles = SimpleNamespace(add_stem_frame=lambda _: None, stems=lambda *args: [])
    reference = dict(centre_world=[0., .05, 0.], diameter_m=.045, sphere_radius_m=.024)
    ctx.closing_target = lambda *args: reference
    ctx.geometry = SimpleNamespace(can_grasp_at_pose=lambda *args, **kwargs: True)
    monkeypatch.setattr(worker, "tool_pose", lambda *args: np.eye(4))
    monkeypatch.setattr(worker, "stem_in_grasp", lambda *args, **kwargs: pytest.fail("grasp already confirmed"))
    frame = SimpleNamespace(stamp=9.9, metadata={})
    args = ([0., 0., 0.], .2, .3, [225., 183., 177.], reference, recovery)
    assert ctx.execute(1, "grasp_clearance", (frame, None), args) == dict(
        stem=None, capture_stamp=frame.stamp, fruit_reference=reference, grasp_confirmed=True,
    )


@pytest.mark.parametrize(("depth", "age", "expected"), [(.051, 1.98, True), (.067, 1.98, False),
                                                          (.051, 2.51, False)])
def test_stopped_entry_can_start_grasp_checks_with_fruit_between_fingers(monkeypatch, depth, age, expected):
    from vision_pkg.grab import node as grab

    monkeypatch.setattr(grab, "tool_pose", lambda *args: np.eye(4))
    config = yaml.safe_load((ROOT / "src/vision_pkg/config/vision_grab_harvest.yaml").read_text())
    geometry = FingerGeometry(config["harvest"])
    calls = []
    node = SimpleNamespace(
        entry_grasp_after_pause=dict(centre_world=[.003, depth, -.004],
                                     diameter_m=.047, capture_stamp=10. - age),
        entry_z_verified=True, ee_done=lambda: True,
        cfg=dict(entry_grasp_after_pause_max_age_sec=2.5), geometry=geometry,
        robot={"target": {}}, solver=None, ee={"degrees": [225., 165., 195.]},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_000)),
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
        finish_entry=lambda *, grasp_confirmed: calls.append(grasp_confirmed),
    )
    tracker = dict(stopped=True, measurement_stamp=9.99, joints=[0.] * 3, y_m=.2, z_m=.34)
    assert grab.GrabHarvest.accept_grasp_after_pause(node, tracker) == expected
    assert calls == ([True] if expected else [])


def test_deferred_stationary_anchor_skips_only_nearest_fruit():
    from vision_pkg.grab.node import GrabHarvest
    from vision_pkg.grab.worker import PlanningContext

    anchor = [.1215, .6429, .2769]
    node = GrabHarvest.__new__(GrabHarvest)
    node.fruit_selection_world = anchor
    node.replan_target_world = node.selected_world = [.097, .668, .292]
    node.deferred_fruits_by_view = {}
    node.cfg = {"maximum_entry_replans": 0, "side_view_on_entry_retry": True}
    node.reason, node.entry_replans = "occupied_sweep; retracing to entry start", 0
    node.entry_retry_view_pending = False
    node.get_logger = lambda: SimpleNamespace(info=lambda _: None)
    phases = []
    node.change = lambda phase, _: phases.append(phase)
    node.clear_entry_preview = node.new_scene = lambda: None
    node.set_search_view(0)
    node.finish_entry_replan_return()
    assert node.deferred_fruits == [anchor]
    assert phases == ["SETTLE"] and node.replan_target_world is None
    frame = SimpleNamespace(metadata={"sweep_diagnostics": {}})
    ctx = PlanningContext.__new__(PlanningContext)
    ctx.cfg = {"deferred_fruit_gate_m": .02}
    fruit = lambda i, p: ({}, dict(detection_index=i, centre_world=p))
    right = fruit(3, [.1142, .6536, .2791])
    neighbour = fruit(1, [.137, .648, .279])
    assert ctx.separate_deferred_fruits(frame, [right, neighbour], node.deferred_fruits) == ([neighbour], [right])
    node.set_search_view(-20)
    assert ctx.separate_deferred_fruits(frame, [right, neighbour], node.deferred_fruits) == ([right, neighbour], [])
    node.set_search_view(0)
    assert ctx.separate_deferred_fruits(frame, [right, neighbour], node.deferred_fruits) == ([neighbour], [right])


def test_bad_depth_never_uses_background(geometry):
    mask = np.ones((30, 30), bool)
    frame = SimpleNamespace(depth=np.full((30, 30), 0.64), intr=None)
    with pytest.raises(ValueError, match="depth"):
        fit_fruit(frame, {"mask": mask}, geometry.cfg)


def test_segmentation_required(geometry):
    with pytest.raises(ValueError, match="segmentation"):
        fit_fruit(None, {}, geometry.cfg)


def test_signed_current():
    from ee_grab_pkg.transport import signed

    assert signed(65535, 16) == -1
    assert signed(0, 16) == 0


class FakeBus:
    _comm_success = 0


def server():
    s = SharedDxlServer.__new__(SharedDxlServer)
    s.limits = DEFAULT_LIMITS_DEG.copy()
    s.owner = None
    s.enabled = True
    s.fault = None
    s.sample = lambda: dict(
        axes=[dict(id=i, degree=v) for i, v in zip((2, 3, 4), (180, 193, 180))]
    )
    s.writes = []
    s.write = lambda *args: s.writes.append(args)
    s.write_goals = lambda args: s.writes.append(args)
    return s


def test_limit_recovery_direction():
    s = server()
    assert s.dispatch(dict(op="move", owner="a", degrees=[180, 191, 180]))["accepted"]
    with pytest.raises(ValueError):
        s.dispatch(dict(op="move", owner="a", degrees=[180, 194, 180]))


def test_shared_bus_uses_yaml_limits_for_move_and_home(tmp_path):
    from threading import RLock

    q3 = SimpleNamespace(io_lock=RLock(), params={
        "DXL_3_MAX_DEG": 200.0,
        "DXL_4_MIN_DEG": 160.0,
    })
    bus = SharedDxlServer(q3, str(tmp_path / "ee.sock"))
    writes = []
    bus.sample = lambda: dict(axes=[
        dict(id=2, degree=180.0), dict(id=3, degree=202.0), dict(id=4, degree=158.0)
    ])
    bus.write_goals = writes.append
    bus.enabled = True
    bus.last_command = float("inf")
    try:
        assert bus.dispatch(dict(op="move", owner="a", degrees=[180., 200., 160.]))["accepted"]
        with pytest.raises(ValueError, match="outside"):
            bus.dispatch(dict(op="move", owner="a", degrees=[180., 203., 157.]))
        result = bus.dispatch(dict(
            op="home_step", owner="a", degrees=[180., 203., 157.],
            home_degrees=[180., 198., 162.],
        ))
        assert result["degrees"] == [180., 202., 158.]
        with pytest.raises(ValueError, match="invalid EE home"):
            bus.dispatch(dict(
                op="home_step", owner="a", degrees=[180., 201., 159.],
                home_degrees=[180., 201., 159.],
            ))
        assert len(writes) == 2
    finally:
        bus.enabled = False
        bus.close()


def test_nan_rejected_before_motor_write():
    s = server()
    with pytest.raises(ValueError):
        s.dispatch(dict(op="move", owner="a", degrees=[180, float("nan"), 180]))
    assert not s.writes


def test_competing_owner_rejected():
    s = server()
    s.owner = "a"
    with pytest.raises(RuntimeError, match="owner"):
        s.dispatch(dict(op="move", owner="b", degrees=[180, 180, 180]))


@pytest.mark.parametrize("drive_mode", (0, 4))
def test_fast_ee_profile_uses_velocity_based_drive_mode(drive_mode):
    s = server()
    s.read = lambda ident, address, size: {
        10: drive_mode, 11: 3 if ident == 2 else 5, 38: 200, 64: 1, 132: 2048,
    }[address]
    request = dict(op="enable", owner="ee", current_cap_ma=350., speed_deg_s=20.,
                   profile_acceleration_deg_s2=170.)
    if drive_mode:
        with pytest.raises(RuntimeError, match="velocity-based profile"):
            s.dispatch(request)
        assert not s.writes
    else:
        assert s.dispatch(request)["enabled"]
        assert [(ident, 108, 8, 4) for ident in (2, 3, 4)] == [
            write for write in s.writes if write[1] == 108
        ]


@pytest.mark.parametrize(
    ("source", "replies", "attempts", "fault"),
    [
        ("register", [3, 0], 2, None),
        ("group", [3, 0], 2, None),
        ("register", [3, 3, 3], 3, "exhausted 3 EE telemetry attempts"),
        ("register", [3, 0x83], 2, "error=131"),
        ("hardware", [3, 0], 2, "ID3 hardware error=4"),
    ],
)
def test_ee_crc_retries_entire_sample(monkeypatch, source, replies, attempts, fault):
    import dynamixel_sdk

    class Group:
        count = 0

        def __init__(self, *args):
            pass

        def addParam(self, ident):
            pass

        def txPacket(self):
            Group.count += 1
            return 0

    codes = iter(replies)

    def read_group(port, ident, length):
        error = next(codes) if source == "group" and ident == 3 else 0
        payload = bytearray(21)
        struct.pack_into("<hiI", payload, 0, -Group.count, 0, 2000 + Group.count)
        return payload, 0, error

    def read_register(port, ident, address):
        error = next(codes) if source != "group" and ident == 3 else 0
        status = 4 if source == "hardware" and ident == 3 and not error else 0
        return status, 0, error

    def check(comm, error, operation):
        if comm or error:
            raise RuntimeError(f"{operation} failed: error={error}")

    monkeypatch.setattr(dynamixel_sdk, "GroupSyncRead", Group)
    bus = SharedDxlServer.__new__(SharedDxlServer)
    bus.q3 = SimpleNamespace(
        _comm_success=0, _check=check,
        packet=SimpleNamespace(readRx=read_group, read1ByteTxRx=read_register),
        port=SimpleNamespace(ser=SimpleNamespace(reset_input_buffer=lambda: None)),
    )
    bus.models = {2: 1120, 3: 1020, 4: 1020}
    bus._last_sample = None
    bus.fault = None
    if fault:
        with pytest.raises(RuntimeError, match=fault):
            bus.sample()
        assert bus._last_sample is None
    else:
        sample = bus.sample()
        assert sample["sync_read_retries"] == 1
        assert sample["axes"][1]["current_ma"] == pytest.approx(-2 * 2.69)
        assert sample["axes"][1]["degree"] == pytest.approx(2002 * 360 / 4096)
    assert Group.count == attempts


@pytest.mark.parametrize("overlap", [False, True])
def test_entry_filters_masks_before_3d_and_reuses_surface(monkeypatch, overlap):
    from vision_pkg.grab import worker

    context = worker.PlanningContext.__new__(worker.PlanningContext)
    context.cfg = dict(entry_require_mask_and_3d=True, entry_strict_association_gate_m=0.035,
                      entry_target_association_ambiguity_m=0.01, maximum_diameter_change_m=0.03,
                      opening_margin_m=0.005, entry_replan_shift_m=0.005,
                      entry_replan_z_tolerance_m=0.010, maximum_observation_age_sec=0.6,
                      roll_candidates_deg=[180, 150, 210])
    context.robot = {"target": {}}
    context.solver = context.geometry = None
    monkeypatch.setattr(context, "gap_axis_camera", lambda roll: roll)
    indexed = []
    context.tomato_obstacles = SimpleNamespace(views=[], for_target=lambda ref: indexed.append(ref))
    nearby = np.zeros((48, 48), dtype=bool)
    nearby[19:24, 19:24] = True
    far = np.zeros_like(nearby)
    far[38:, 38:] = True
    frame = SimpleNamespace(
        metadata={"sweep_diagnostics": {}}, stamp=1.2, frame_id="tracking_base",
        t_map_camera=np.eye(4), intr=SimpleNamespace(project=lambda point: [20, 20]),
        detections=[dict(class_name="tomato", mask=mask, index=i)
                    for i, mask in enumerate([nearby, nearby if overlap else far, far])]
        + [dict(class_name="main-stem", mask=far, index=3)],
    )
    fitted = []
    projections = []
    surface = np.ones((120, 3))

    def fit(frame, detection, cfg, axis, *, include_surface):
        fitted.append(detection["index"])
        assert include_surface
        x = 0.001 if detection["index"] == 0 else 0.050
        return dict(centre=np.array([x, 0, 0.2]), diameter=0.04, surface_points=surface)

    def diameter(points, cfg, axis):
        assert points is surface
        projections.append(axis)
        return 0.04, axis

    def plan(*args, **kwargs):
        if "diameter_for_roll" not in kwargs:
            raise ValueError("occupied_sweep")
        for roll in (150, 210):
            kwargs["diameter_for_roll"](roll)
        return dict(waypoints=[{}, {"joints": [0, 0, 0]}],
                    degrees=[150, 170, 190], gap_m=0.045, diameter_m=0.04)

    monkeypatch.setattr(worker, "fit_fruit", fit)
    monkeypatch.setattr(worker, "fruit_diameter", diameter)
    monkeypatch.setattr(worker, "plan_entry", plan)
    result = context.update_entry(
        frame, dict(centre_world=[-0.01, 0, 0.2], diameter_m=0.04, gap_m=0.045,
                    degrees=[180, 170, 190]),
        [0, 0, 0.2], dict(joints=[0, 0, 0], y_m=0, z_m=0.2),
        [180, 170, 190], dict(capture_stamp=1.0, detection_index=0), False,
        dict(opening_in_progress=False, next_waypoint=None),
    )
    assert result["path_status"] == "updated"
    assert fitted == ([0, 1] if overlap else [0])
    assert projections == [150, 210]
    assert indexed[0]["detection_index"] == 0


@pytest.mark.parametrize("current_clear", [True, False])
def test_z_stop_publishes_identity_before_sweep_and_keeps_feasible_roll(monkeypatch, current_clear):
    from vision_pkg.grab import worker

    ctx = worker.PlanningContext.__new__(worker.PlanningContext)
    ctx.scene = 7
    events = []
    ctx.match_sender = SimpleNamespace(send=events.append)
    ctx.cfg = dict(maximum_diameter_change_m=.03, opening_margin_m=.005,
                   entry_replan_shift_m=.005, roll_candidates_deg=[135., 180., 225.])
    ctx.robot = {"target": {}}
    ctx.solver = ctx.geometry = None
    ctx.tomato_obstacles = SimpleNamespace(
        add=lambda frame: events.append("obstacles"), for_target=lambda reference: None,
        stems=lambda *args: [])
    centre = np.array([0., 0., .2])
    ctx.match_entry_fruit = lambda *args: (0, {"centre": centre, "diameter": .05}, centre)
    plan = dict(centre_world=centre, gap_m=.055, diameter_m=.05, degrees=[225, 170, 190])
    tracker = dict(token="z1", joints=[0, 0, 0], y_m=0., z_m=.15)
    frame = SimpleNamespace(stamp=1., metadata={}, detections=[{}])

    def solve(*args, **kw):
        rolls = args[-1]["roll_candidates_deg"]
        events.append(rolls)
        assert kw["fixed_z"] and kw["continuous"] and kw["roll_change_from"] == plan["degrees"]
        if rolls == [225.] and not current_clear:
            raise ValueError("occupied_sweep")
        return dict(waypoints=[{}, {}], degrees=[rolls[-1], 170, 190],
                    gap_m=.055, diameter_m=.05)

    monkeypatch.setattr(worker, "plan_entry", solve)
    result = ctx.update_entry(frame, plan, centre, tracker, plan["degrees"], None, True,
                              register_obstacles=True)
    assert events[:3] == [("match", 7, "z1", 1., centre.tolist()), "obstacles", [225.]]
    assert events[3:] == ([] if current_clear else [[135., 180.]])
    assert result["degrees"][0] == (225. if current_clear else 180.)


@pytest.mark.parametrize("case", ["rescued", "disabled", "small_shift", "raw_success",
                                  "worse_shift", "blocked"])
def test_entry_depth_refit_retries_only_failed_large_shift(monkeypatch, case):
    from vision_pkg.grab import worker
    from vision_pkg.hook.data import Frame

    ctx = worker.PlanningContext.__new__(worker.PlanningContext)
    ctx.cfg = dict(entry_replan_shift_m=.010, entry_replan_z_tolerance_m=.010,
                   entry_replan_depth_filter_sd_m=0.0 if case == "disabled" else .004,
                   replan_target_gate_m=.020, entry_strict_association_gate_m=.035,
                   entry_require_mask_and_3d=True, opening_margin_m=.005,
                   maximum_diameter_change_m=.030, roll_candidates_deg=[180])
    ctx.robot, ctx.solver, ctx.geometry = {"target": {}}, None, None
    ctx.gap_axis_camera = lambda roll: [1., 0., 0.]
    raw_depth = np.full((5, 6), .200, dtype=np.float32)
    raw_depth[2, 3] = .220
    mask = np.zeros_like(raw_depth, dtype=bool)
    mask[2, 2:4] = True
    sweep = object()
    ctx.tomato_obstacles = SimpleNamespace(views=[], for_target=lambda ref: sweep)
    frame = Frame(np.zeros((5, 6, 3), np.uint8), raw_depth, None, np.eye(4), 1.2,
                  [dict(mask=mask, fruit_id=23)], metadata={"sweep_diagnostics": {"entry_association": {}}})
    planned = np.array([0., 0., .200])
    raw = np.array([.008 if case == "small_shift" else .014, 0., .200])
    refined = np.array([.016 if case == "worse_shift" else .004, 0., .200])
    original = dict(centre=raw, diameter=.043, sphere_radius_m=.024)
    ctx.match_entry_fruit = lambda *args: (0, original, raw)
    calls = []

    def fit(filtered, detection, cfg, axis):
        calls.append("refit")
        assert detection["fruit_id"] == 23 and np.isnan(filtered.depth[2, 3])
        assert filtered.depth[1, 3] == raw_depth[1, 3]
        return dict(centre=refined, diameter=.040, sphere_radius_m=.023)

    def plan(frame_arg, fruit, q, y, z, solver, geometry, target, cfg, **options):
        assert frame_arg is frame and frame_arg.metadata["tomato_sweep"] is sweep
        assert frame_arg.depth[2, 3] == np.float32(.220)
        assert options["fixed_z"] and options["fixed_yaw"] == 1.5 and y == .11 and z == .22
        assert fruit["diameter"] == .043
        filtered = fruit["centre"] is refined
        calls.append("filtered_plan" if filtered else "raw_plan")
        if (not filtered and case != "raw_success") or case == "blocked":
            raise ValueError("occupied_sweep" if filtered else "IK_branch_jump")
        return dict(waypoints=[{}, {"joints": [0., 0., 0.]}], degrees=[180, 170, 190],
                    gap_m=.048, diameter_m=.043)

    monkeypatch.setattr(worker, "fit_fruit", fit)
    monkeypatch.setattr(worker, "plan_entry", plan)
    initial = dict(centre_world=planned, diameter_m=.042, gap_m=.047,
                   degrees=[180, 170, 190], entry_yaw_rad=1.5)
    tracker = dict(joints=[0., 0., 0.], y_m=.11, z_m=.22)
    result = ctx.update_entry(frame, initial, planned, tracker, initial["degrees"], None, True)
    retry = frame.metadata["sweep_diagnostics"]["entry_association"].get("depth_filter_retry")
    expected_calls = {
        "rescued": ["raw_plan", "refit", "filtered_plan"],
        "blocked": ["raw_plan", "refit", "filtered_plan"],
        "worse_shift": ["raw_plan", "refit"],
    }
    assert calls == expected_calls.get(case, ["raw_plan"])
    assert (result["path_status"] == "updated") is (case in ("rescued", "raw_success"))
    if case == "rescued":
        assert retry["accepted"] and result["fruit_reference"]["track_id"] == 23
        np.testing.assert_allclose(result["centre"], refined)
        assert result["fruit_reference"]["capture_stamp"] == frame.stamp
    elif case in ("blocked", "worse_shift"):
        assert not retry["accepted"] and retry["reason"]
        assert result["path_error"] == "IK_branch_jump"
    else:
        assert retry is None


def test_entry_local_depth_keeps_locked_pose_when_metric_fit_fails(monkeypatch):
    from vision_pkg.grab import worker

    ctx = worker.PlanningContext.__new__(worker.PlanningContext)
    ctx.cfg = dict(
        entry_require_mask_and_3d=True, entry_strict_association_gate_m=.035,
        entry_target_association_ambiguity_m=.01, entry_replan_shift_m=.005,
        entry_replan_z_tolerance_m=.010, entry_surface_gate_m=.008,
        entry_geometry_refresh_sec=.3,
    )
    ctx.gap_axis_camera = lambda _: 0
    centre = np.array([0., 0., .20])
    radius = .025
    camera_pose = np.eye(4)
    camera_pose[2, 3] = .03  # The camera moved after the reference fit.
    local_centre = centre - camera_pose[:3, 3]
    v, u = np.indices((41, 41))
    rays = np.stack(((u - 20) / 300, (v - 20) / 300, np.ones_like(u)), axis=-1)
    ray_sq = np.sum(rays**2, axis=2)
    along = rays @ local_centre
    front = (along - np.sqrt(along**2 - ray_sq * (local_centre @ local_centre - radius**2))) / ray_sq
    front[::3] = np.nan
    frame = SimpleNamespace(
        frame_id="tracking_base", stamp=1.1, t_map_camera=camera_pose, depth=front,
        intr=SimpleNamespace(project=lambda _: [20, 20]), ray_grid=lambda: rays,
        metadata={"sweep_diagnostics": {}},
        detections=[dict(class_name="tomato", mask=np.ones_like(front, dtype=bool))],
    )
    ref = dict(sphere_radius_m=radius, capture_stamp=1., metric_attempt_stamp=1.)
    plan = dict(centre_world=centre, diameter_m=.05)
    fits = []

    def invalid_fit(*args, **kwargs):
        fits.append(True)
        raise ValueError("fruit sphere residual 4.0 mm exceeds limit")

    monkeypatch.setattr(worker, "fit_fruit", invalid_fit)

    def match(recheck=False):
        return ctx.match_entry_fruit(frame, centre, [180.] * 3, plan, ref, recheck)

    assert match()[1]["local_surface_only"] and not fits
    frame.stamp = 1.35
    result = match()
    assert result[2] == pytest.approx(centre)
    assert result[1]["metric_attempt_stamp"] == frame.stamp and len(fits) == 1
    assert frame.metadata["sweep_diagnostics"]["entry_association"]["candidates"][-1]["reason"].startswith("fruit sphere residual")
    assert match(recheck=True)[2] == pytest.approx(centre)
    assert len(fits) == 2  # A new metric fit is still attempted when stopped.

    frame.detections *= 2
    assert match() is None  # Overlapping masks cannot use the local shortcut.
    frame.detections.pop()
    frame.depth = front + 0.04
    assert match() is None  # Depth behind the selected fruit cannot renew it.
    frame.depth = front
    plan["centre_world"] = centre + [.01, 0., 0.]
    assert match() is None  # A provisional shift requires metric evidence.
    plan["centre_world"] = centre
    monkeypatch.setattr(worker, "fit_fruit", lambda *args, **kwargs: dict(
        centre=local_centre + [.04, 0., 0.], diameter=.05,
    ))
    assert match() is None  # A conflicting 3D centre beats the local check.


def test_entry_uses_unique_partial_mask_with_matching_surface(geometry):
    from vision_pkg.grab import worker

    class Intrinsics(tuple):
        def project(self, point):
            return np.asarray(point[:2]) * 300 / point[2] + 40

    ctx = worker.PlanningContext.__new__(worker.PlanningContext)
    ctx.cfg = dict(geometry.cfg, entry_require_mask_and_3d=True, entry_strict_association_gate_m=.035,
                   entry_target_association_ambiguity_m=.01, entry_replan_shift_m=.01,
                   entry_replan_z_tolerance_m=.01, entry_partial_surface_enabled=True,
                   entry_surface_gate_m=.008)
    ctx.gap_axis_camera = lambda _: None
    centre, radius = np.array([0., 0., .2]), .03
    v, u = np.indices((81, 81))
    rays = np.stack(((u - 40) / 300, (v - 40) / 300, np.ones_like(u)), axis=-1)
    ray_sq = np.sum(rays**2, axis=2)
    along = rays @ centre
    depth = (along - np.sqrt(np.maximum(0, along**2 - ray_sq * (centre @ centre - radius**2)))) / ray_sq
    mask = (u >= 52) & (u <= 62) & (abs(v - 40) < 16)
    detection = dict(class_name="tomato", mask=mask)
    frame = SimpleNamespace(frame_id="tracking_base", stamp=1.1, t_map_camera=np.eye(4),
                            intr=Intrinsics((300, 300, 40, 40)), depth=depth, ray_grid=lambda: rays,
                            metadata={"sweep_diagnostics": {}}, detections=[detection])
    plan, ref = dict(centre_world=centre, diameter_m=.05), dict(sphere_radius_m=radius)
    def match():
        return ctx.match_entry_fruit(frame, centre, [180.] * 3, plan, ref, True)
    result = match()
    assert result[1]["partial_surface"] and result[1]["diameter"] == .05
    assert result[2] == pytest.approx(centre)
    frame.detections.append(detection)
    assert match() is None
    frame.detections.pop()
    frame.depth = depth + .03
    assert match() is None


def test_late_unmasked_surface_requires_red_matching_depth_and_no_other_fruit(geometry):
    from vision_pkg.grab import worker

    ctx = worker.PlanningContext.__new__(worker.PlanningContext)
    ctx.cfg = dict(geometry.cfg, entry_surface_gate_m=.008, entry_reobserve_timeout_sec=3.,
                   maximum_observation_age_sec=.6)
    ctx.cfg["ripe_surface_hsv"] = dict(hue_low_max=10, hue_high_min=170,
                                      min_saturation=60, min_value=50)

    class Intrinsics(tuple):
        def project(self, point):
            return np.asarray(point[:2]) * 300 / point[2] + 40

    centre, radius = np.array([0., 0., .2]), .03
    v, u = np.indices((81, 81))
    rays = np.stack(((u - 40) / 300, (v - 40) / 300, np.ones_like(u)), axis=-1)
    ray_sq = np.sum(rays**2, axis=2)
    along = rays @ centre
    depth = (along - np.sqrt(np.maximum(0, along**2 - ray_sq * (centre @ centre - radius**2)))) / ray_sq
    rgb = np.full((81, 81, 3), 240, dtype=np.uint8)
    rgb[:, :45] = [0, 0, 220]
    frame = SimpleNamespace(stamp=1.2, t_map_camera=np.eye(4), rgb=rgb,
                            intr=Intrinsics((300, 300, 40, 40)), depth=depth,
                            ray_grid=lambda: rays, detections=[])
    ref = dict(centre_world=centre, sphere_radius_m=radius, capture_stamp=1., track_id=7)
    assert ctx.match_unmasked_entry_surface(frame, ref)["matching_points"] >= 48
    frame.detections = [dict(class_name="tomato", fruit_id=3, mask=u < 45)]
    assert ctx.match_unmasked_entry_surface(frame, ref) is None
    frame.detections = []
    frame.depth = depth + .03
    assert ctx.match_unmasked_entry_surface(frame, ref) is None
    frame.depth = depth
    frame.stamp = 5.
    assert ctx.match_unmasked_entry_surface(frame, ref) is None


def test_late_stopped_plan_requires_new_sweep_and_stable_target(monkeypatch):
    from vision_pkg.grab import worker

    ctx = worker.PlanningContext.__new__(worker.PlanningContext)
    ctx.cfg = dict(entry_replan_shift_m=.005, entry_replan_z_tolerance_m=.010)
    ctx.solver = SimpleNamespace(limits=None)
    ctx.geometry, ctx.robot = None, {"target": {}}
    tracker = dict(joints=[0, 0, 0], y_m=0., z_m=.15)
    cached = dict(centre=[0, 0, .2], degrees=[150, 170, 190], gap_m=.055,
                  route=[{"joints": [0, .01, 0], "z_m": .15}], diameter_m=.05)
    calls = []
    monkeypatch.setattr(worker, "certify_opening_segment", lambda *a: calls.append("ee"))
    monkeypatch.setattr(worker, "continuous_samples", lambda *a: cached["route"])
    def certify(*args, **kw):
        calls.append("xy")
        if args[0].occupied:
            raise ValueError("occupied_sweep")
    monkeypatch.setattr(worker, "certify_waypoints", certify)
    def validate(frame, x, width):
        result = {"centre": [x, 0, .2]}
        view = SimpleNamespace(occupied=frame == "occupied", metadata={})
        ok = ctx.recheck_entry_candidate(view, cached, result, tracker, cached["degrees"],
                                         width, .005, {}, tracker["y_m"])
        assert ("route" in result) == ok
        return ok
    assert not validate("clear", .006, .05)
    assert not validate("clear", .000, .06)
    assert not calls
    assert not validate("occupied", .001, .05)
    assert validate("clear", .001, .05)
    assert calls == ["ee", "xy", "ee", "xy"]


def test_early_match_is_scoped_and_cannot_authorize_motion():
    from multiprocessing import Pipe
    from vision_pkg.grab.node import GrabHarvest

    receiver, sender = Pipe(False)
    node = SimpleNamespace(match_receiver=receiver, entry_job=object(), scene=1,
                           arm_command={"token": "new"}, last_adapt_stamp=9.8, frame=SimpleNamespace(stamp=9.85),
                           entry_job_origin={"checked_through": 2}, index=2,
                           entry_last_seen_at=None, entry_last_checked_at=None, entry_route_blocked=False,
                           cfg=dict(maximum_observation_age_sec=.6, entry_replan_shift_m=.005,
                                    entry_replan_z_tolerance_m=.010),
                           plan={"centre_world": [0., 0., .2]},
                           recent_target_visible=lambda *_: True,
                           get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**10)))
    def send(kind, scene, token, stamp, centre=(0., 0., .2)):
        sender.send((kind, scene, token, stamp, centre))
        GrabHarvest.receive_entry_matches(node, 20., False)
    try:
        send("match", 0, "new", 9.8)
        send("match", 1, "previous", 9.8)
        node.last_adapt_stamp = 9.
        send("match", 1, "new", 9.)
        assert node.entry_last_seen_at is None
        node.last_adapt_stamp = 9.8
        send("match", 1, "new", 9.8)
        assert node.entry_last_seen_at == pytest.approx(19.8)
        assert node.entry_last_checked_at is None
        node.index = 3
        send("clear", 1, "new", 9.8)
        assert node.entry_last_checked_at is None
        node.index = 2
        send("clear", 1, "new", 9.8)
        assert node.entry_last_checked_at == pytest.approx(19.8)
        node.entry_last_seen_at = None
        send("match", 1, "new", 9.8, (.006, 0., .2))
        assert not node.entry_route_blocked  # An unconfirmed fit cannot cancel a checked path.
        send("invalidated", 1, "new", 9.8, (.006, 0., .2))
        assert node.entry_route_blocked
        assert node.entry_last_seen_at == pytest.approx(19.8)
        assert node.entry_last_checked_at == pytest.approx(19.8)
    finally:
        receiver.close()
        sender.close()


def test_base_hold_rejects_stale_odometry_and_cumulative_motion(monkeypatch):
    from vision_pkg.grab import supervisor

    monkeypatch.setattr(supervisor.time, "monotonic", lambda: 10.0)
    origin = dict(pose=[0., 0., 0.], frame="odom", stamp=9.)
    small = dict(origin, pose=[.0001, 0., .00057], stamp=10.,
                 angular_rad_s=.0114, linear_m_s=.002, stopped=False)
    node = SimpleNamespace(
        state="GRABBING", mode="navigation", grab_base_origin=origin,
        odom=(small, 10.), odom_history=[small],
        nc=dict(odom_timeout_sec=.5, stop_linear_m_s=.005, stop_angular_rad_s=.01),
        valid_stamp=lambda *_: True,
    )
    assert supervisor.GrabSupervisor.base_stopped(node)
    node.odom_history.insert(0, dict(small, stamp=9.95))
    assert not supervisor.GrabSupervisor.base_stopped(node)
    node.odom_history = [dict(small, stamp=9.95, yaw_rate_rad_s=-.0114),
                         dict(small, yaw_rate_rad_s=.0114)]
    assert supervisor.GrabSupervisor.base_stopped(node)
    node.odom_history[0]["yaw_rate_rad_s"] = .0114
    assert not supervisor.GrabSupervisor.base_stopped(node)
    node.odom_history = [small]
    node.odom = (dict(small, pose=[.0011, 0., 0.]), 10.)
    assert not supervisor.GrabSupervisor.base_stopped(node)
    node.odom = (small, 9.)
    assert not supervisor.GrabSupervisor.base_stopped(node)


def test_integrated_base_hold_limits(monkeypatch):
    from vision_pkg.grab import supervisor

    monkeypatch.setattr(supervisor.time, "monotonic", lambda: 10.0)
    origin = dict(pose=[0., 0., 0.], frame="odom", stamp=9.)
    sample = dict(origin, pose=[.009, 0., math.radians(2.9)], stamp=10.,
                  linear_m_s=.016, angular_rad_s=.045, stopped=False)
    node = SimpleNamespace(
        state="GRABBING", mode="navigation", grab_base_origin=origin,
        odom=(sample, 10.), odom_history=[dict(sample, stamp=9.95), sample],
        nc=dict(odom_timeout_sec=.5, stop_linear_m_s=.01, stop_angular_rad_s=.02,
                grab_hold_displacement_m=.01, grab_hold_yaw_deg=3.,
                grab_hold_linear_m_s=.02, grab_hold_angular_rad_s=.05),
        valid_stamp=lambda *_: True,
    )
    assert supervisor.GrabSupervisor.base_stopped(node)
    for pose in ([.0101, 0., 0.], [0., 0., math.radians(3.1)]):
        node.odom = (dict(sample, pose=pose), 10.)
        assert not supervisor.GrabSupervisor.base_stopped(node)
    node.odom = (sample, 10.)
    node.odom_history[-1] = dict(sample, angular_rad_s=.101)
    assert not supervisor.GrabSupervisor.base_stopped(node)


def test_grab_recovery_waits_for_measured_stop_and_confirmed_ee_unload():
    from vision_pkg.grab.supervisor import GrabSupervisor

    commands, transitions = [], []
    recovery = dict(phase="waiting_for_measured_stop")
    gripper = dict(boot="ee-boot", fault="gripper roll stalled",
                   stall_recovery_available=True, measurement_valid=True)
    tracker = dict(stopped=False, measurement_stamp=10.)
    node = SimpleNamespace(
        expected_tracker=lambda mode: mode == "HOLD", tracker=(tracker, 10.),
        valid_stamp=lambda *_: True, pc={"status_timeout_sec": 1.2},
        base_stopped=lambda: True, nav_idle=lambda: True, mode="stationary", straight=None,
        worker_ready=lambda **_: True, fresh=lambda *_: True, ee_health=(gripper, 10.),
        ee_prepared_boot="ee-boot", grab_recovery_command=None, session="s", request_id=2,
        get_logger=lambda: SimpleNamespace(warning=lambda _: None),
        publish_ee_command=commands.append, transition=lambda *args: transitions.append(args),
        remember_selected_target=lambda _: None,
    )
    GrabSupervisor.step_grab_return(node, recovery)
    assert not commands and not transitions
    tracker["stopped"] = True
    GrabSupervisor.step_grab_return(node, recovery)
    assert len(commands) == 1 and commands[0]["op"] == "recover_stall"
    gripper.update(fault=None, done=True, token="old")
    GrabSupervisor.step_grab_return(node, recovery)
    assert not transitions
    gripper["token"] = commands[0]["token"]
    GrabSupervisor.step_grab_return(node, recovery)
    assert [(state, mode) for state, _, mode in transitions] == [("RETURNING", "RETURN")]


def test_q3_feedback_recovery_requires_new_hold_and_measured_stop(monkeypatch):
    from collections import deque
    from unittest.mock import Mock
    from arm_controller_pkg.arm_controller_grab_tracker import GrabTracker
    from arm_controller_pkg import arm_controller_grab_tracker
    from arm_controller_pkg.modules.can_mixed_backend import DynamixelFeedbackLost

    t = SimpleNamespace(
        dxl_interruption=(("s", 1, 10), 0.), hard_stop_requested=False,
        mission_cfg={"recovery": {"wait_timeout_sec": 45.}}, mc={"command_lease_sec": .5},
        request=(dict(session="s", cycle=1, request=10, mode="GRAB"), 1.),
        applied=("s", 1, 10), move_started=1., samples=deque(), stopped=False,
        stage_position=lambda: .1, current_z=lambda: .2, diag={},
        y_control=SimpleNamespace(poll=Mock(), ready=True, state={"received": 2.}),
        z_control=SimpleNamespace(backend=SimpleNamespace(tick=lambda _: {
            "homed": True, "received_monotonic": 2.,
        })),
        backend=SimpleNamespace(stopped_feedback_after_dxl_loss=Mock(),
                                hold_after_dxl_loss=Mock()),
        _fault=Mock(), get_logger=lambda: SimpleNamespace(info=lambda _: None),
    )
    t._enter = lambda command: setattr(t, "applied", ("s", 1, command["request"]))
    t._measure_stop = lambda *_: setattr(t, "stopped", True)
    GrabTracker._recover_dxl_hold(t, 1.)
    t.backend.stopped_feedback_after_dxl_loss.assert_not_called()
    t.request = (dict(session="s", cycle=1, request=11, mode="HOLD"), 2.)
    GrabTracker._recover_dxl_hold(t, 2.)
    t.backend.hold_after_dxl_loss.assert_not_called()
    q = [.5, 1., -.5]
    t.backend.stopped_feedback_after_dxl_loss.side_effect = [
        DynamixelFeedbackLost("lost"), q,
    ]
    monkeypatch.setattr(arm_controller_grab_tracker.time, "monotonic", lambda: 2.1)
    GrabTracker._recover_dxl_hold(t, 2.1)
    t.backend.hold_after_dxl_loss.assert_not_called()
    monkeypatch.setattr(arm_controller_grab_tracker.time, "monotonic", lambda: 2.2)
    GrabTracker._recover_dxl_hold(t, 2.2)
    t.backend.hold_after_dxl_loss.assert_called_once_with(q)
    t._fault.assert_not_called()
    assert t.dxl_interruption is None and not t.stopped


def test_ee_read_loss_revokes_goals_until_position_hold_is_verified():
    from unittest.mock import Mock
    from ee_grab_pkg.transport import CorruptSyncRead

    bus = SharedDxlServer.__new__(SharedDxlServer)
    bus.enabled, bus.fault, bus.owner = True, None, "ee"
    bus.read = Mock(side_effect=CorruptSyncRead("lost"))
    bus.write_goals = Mock()
    with pytest.raises(CorruptSyncRead):
        bus.dispatch(dict(op="stop", owner="ee"))
    assert not bus.enabled and bus.hold_feedback_pending
    with pytest.raises(CorruptSyncRead):
        bus.dispatch(dict(op="enable", owner="ee"))
    bus.write_goals.assert_not_called()
    bus.sample = lambda: {"axes": [{"id": ident, "degree": 180.} for ident in (2, 3, 4)]}
    bus.read.side_effect = lambda ident, addr, size: 1 if addr == 64 else 2048
    assert bus.dispatch(dict(op="recover_hold", owner="ee"))["held"]
    bus.write_goals.assert_called_once_with([180.] * 3)
    assert not bus.enabled and not bus.hold_feedback_pending


def test_grab_return_waits_for_distinct_stable_ee_feedback():
    from vision_pkg.grab.supervisor import GrabSupervisor

    node = SimpleNamespace(pc={"status_timeout_sec": 1.2},
                           rc={"fresh_samples": 3, "stable_sec": .6},
                           valid_stamp=lambda *_: True)
    recovery = {}
    ee = dict(enabled=False, recovering_telemetry=False, measurement_stamp=10.,
              degrees=[180., 179., 181.])
    for _ in range(5):
        assert not GrabSupervisor.grab_feedback_stable(node, recovery, ee)
    ee["measurement_stamp"] = 10.35
    assert not GrabSupervisor.grab_feedback_stable(node, recovery, ee)
    ee["measurement_stamp"] = 10.7
    assert GrabSupervisor.grab_feedback_stable(node, recovery, ee)
    ee["degrees"][0] += 2.
    ee["measurement_stamp"] = 10.8
    assert not GrabSupervisor.grab_feedback_stable(node, recovery, ee)


def test_y_recovery_requires_operator_request_and_measured_hold():
    from unittest.mock import Mock
    from vision_pkg.grab.supervisor import GrabSupervisor

    tracker = {"y_recovery_ready": False}
    node = SimpleNamespace(
        tracker=(tracker, 1.), state="RECOVERING", y_recovery_authorized=False,
        recovery={"kind": "y_drive"}, ee_health=({"enabled": False}, 1.),
        expected_tracker=lambda mode: mode == "HOLD", base_stopped=lambda: True,
        nav_idle=lambda: True, worker_ready=lambda **_: True, ee_ready=lambda: True,
        fresh=lambda _: True, transition=Mock(),
    )
    assert not GrabSupervisor.recover_y(node, None, SimpleNamespace()).success
    node.transition.assert_not_called()
    tracker["y_recovery_ready"] = True
    assert GrabSupervisor.recover_y(node, None, SimpleNamespace()).success
    assert node.y_recovery_authorized
    assert node.recovery["phase"] == "probing_and_homing_y"
    node.transition.assert_called_once()
    assert not GrabSupervisor.recover_y(node, None, SimpleNamespace()).success


@pytest.mark.parametrize("visible", [True, False])
def test_grasp_retry_requires_new_registered_observation(visible):
    from vision_pkg.grab.node import GrabHarvest

    motions = []
    node = SimpleNamespace(
        fruit_reference={"sphere_radius_m": .022},
        frame=SimpleNamespace(stamp=10., metadata={"registered_pose": True}),
        retry_open_stamp=10., selected_world=[0., 0., .2], started=20.,
        grasp_retry_waypoint={"z_m": .2}, recent_target_visible=lambda *_, **__: visible,
        arm_move=lambda *_, **__: motions.append("correct"),
        start_grasp_retreat=lambda *_, **__: motions.append("retreat"),
        change=lambda *_: None,
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
    )
    GrabHarvest.reobserve_grasp_retry(node, 20.2)
    assert not motions
    node.frame.stamp += .1
    GrabHarvest.reobserve_grasp_retry(node, 21.1)
    assert motions == ["correct" if visible else "retreat"]


def test_release_yaw_keeps_measured_q2_inside_command_limits():
    from vision_pkg.grab.node import GrabHarvest

    commands = []
    node = SimpleNamespace(
        sim=True, cfg={"release_overall_yaw_deg": 90.},
        control={"tracker": {"joints": np.radians([12., 127.99, -50.]).tolist(), "z_m": .2}},
        solver=SimpleNamespace(limits=np.radians([[2., 178.], [-103., 128.], [-128., 128.]])),
        arm_move=commands.append, change=lambda *_: None,
    )
    GrabHarvest.prepare_release(node)
    assert np.degrees(commands[0]["joints"]) == pytest.approx([12., 127., -49.])


def test_rotation_orthogonal():
    r = tool_rotation(0.7, 100)
    assert np.allclose(r.T @ r, np.eye(3)) and np.linalg.det(r) > 0


@pytest.mark.parametrize(
    ("paths", "chosen", "order"),
    [
        ([(0.025, 3.28), (0.030, 3.27)], 0, [0]),
        ([(0.00371, 3.28), (0.00885, 3.27)], 0, [0, 1]),
        ([(0.00029, 8), (0.00371, 3.28)], 1, [0, 1]),
        ([(0.005, 1), (0.0045, 6)], 1, [0, 1]),
        ([(None, 8), (0.00371, 3.28)], 1, [0, 1]),
        ([None, None, None, (0.004, 6)], 3, [0, 1, 2, 3]),
    ],
)
def test_fruit_selection_reuses_frame_and_bounds_comparisons(monkeypatch, geometry, paths, chosen, order):
    from vision_pkg.grab import worker

    worker_context = worker.PlanningContext.__new__(worker.PlanningContext)
    worker_context.cfg = {"clearance_margin_m": 0.001}
    worker_context.robot = {"target": {}}
    worker_context.solver, worker_context.geometry = None, geometry
    worker_context.tomato_obstacles = SimpleNamespace(for_target=lambda ref: (None, [], []))
    monkeypatch.setattr(worker, "tool_pose", lambda *args: np.eye(4))
    frame = SimpleNamespace(metadata={"sweep_diagnostics": {}})
    fruits = [
        dict(centre=np.array([0.1 * i, 0, 0.2]), front=0.17, diameter=0.04,
             depth_support_fraction=1.0 - 0.1 * i)
        for i in range(len(paths))
    ]
    options = [(fruit, dict(detection_index=i, centre_world=fruit["centre"]))
               for i, fruit in enumerate(fruits)]
    seen = []

    def entry(same_frame, _, *args, target_detection_index, **kwargs):
        assert same_frame is frame
        seen.append(target_detection_index)
        path = paths[target_detection_index]
        if path is None:
            raise ValueError("no entry candidate: occupied_sweep")
        return dict(minimum_clearance_m=path[0], minimum_joint_margin_deg=path[1],
                    entry_travel_m=0.1)

    monkeypatch.setattr(worker, "plan_entry", entry)
    result = worker_context.choose_fruit(
        frame, dict(joints=[0, 0, 0], y_m=0, z_m=0), options, fruits, fruits, None, False,
    )
    assert result["fruit_index"] == chosen
    assert result["plan"]["evaluated_fruit_count"] == len(order)
    assert seen == order


@pytest.mark.parametrize(("crowded", "paths", "chosen"), [
    (False, [(.010, .130), (.010, .130)], 0),
    (True, [(.010, .130), (.010, .130)], 1),
    (True, [(.025, .161), (.018, .146)], 0),
])
def test_fruit_selection_balances_path_clearance_distance_and_clutter(monkeypatch, crowded, paths, chosen):
    from scipy.spatial import cKDTree
    from vision_pkg.grab import worker

    pose = np.eye(4)
    pose[:3, 3] = [.10, 0., .30]
    monkeypatch.setattr(worker, "tool_pose", lambda *args: pose)
    monkeypatch.setattr(worker, "plan_entry", lambda *args, target_detection_index, **kw: dict(
        minimum_clearance_m=paths[target_detection_index][0], minimum_joint_margin_deg=6.,
        entry_travel_m=paths[target_detection_index][1],
    ))
    ctx = worker.PlanningContext.__new__(worker.PlanningContext)
    ctx.cfg, ctx.robot, ctx.solver = {"clearance_margin_m": .001}, {"target": {}}, None
    ctx.geometry = SimpleNamespace(tip_poses=lambda _: [([-.01, .10, 0.], None), ([.01, .10, 0.], None)])
    points = [[.126, .161, .301], [.126, .162, .301], [.134, .161, .301]]
    stem_cloud = cKDTree(points), [{"class_name": "main-stem"}] * 3, []
    ctx.tomato_obstacles = SimpleNamespace(for_target=lambda ref:
        stem_cloud if crowded and ref["detection_index"] == 0 else (None, [], []))
    fruits = [dict(centre=np.asarray(p), diameter=.04, sphere_radius_m=.02,
                   front=p[2] - .02, depth_support_fraction=1.)
              for p in ([.10, .16, .30], [.16, .10, .29])]
    options = [(f, dict(detection_index=i, centre_world=f["centre"])) for i, f in enumerate(fruits)]
    frame = SimpleNamespace(metadata={"sweep_diagnostics": {}})
    result = ctx.choose_fruit(frame, dict(joints=[0.] * 3, y_m=0., z_m=.30), options, fruits, fruits, None, False)
    assert result["fruit_index"] == chosen
    scores = {s["detection_index"]: s for s in frame.metadata["sweep_diagnostics"]["fruit_selection"]["shortlist"]}
    assert scores[0]["hand_surface_distance_m"] == pytest.approx(.04)
    assert scores[1]["hand_surface_distance_m"] == pytest.approx(math.hypot(.06, .01) - .02)
    assert scores[0]["nearby_stem_voxels"] == (2 if crowded else 0)


def test_low_truss_selection_skips_unreachable_z_and_plans_for_higher_fruit(monkeypatch):
    from vision_pkg.grab import planner, worker

    monkeypatch.setattr(planner, "collision_check", lambda *a, **kw: (True, None, .02))
    monkeypatch.setattr(planner, "stem_in_grasp", lambda *a, **kw: None)
    ctx = worker.PlanningContext.__new__(worker.PlanningContext)
    ctx.cfg = dict(clearance_margin_m=.001, j3_to_horn_m=[0., 0., -.113],
                   grasp_z_offset_m=.005, yaw_offsets_deg=[0.], roll_candidates_deg=[180.],
                   maximum_entry_m=.25, waypoint_step_m=.02, opening_margin_m=.005)
    ctx.robot = dict(target=dict(camera_reference_yaw_deg=0.),
                     z_tracking=dict(min_position_m=.005, max_position_m=.45))
    ctx.solver = SimpleNamespace(lengths=[.2, .1, .2, .1], limits=np.array([[-1., 1.]] * 3),
                                 forward_kinematics=lambda q: np.array([.1, .0, .0]),
                                 solve_tracking=lambda goal, seed: SimpleNamespace(success=True, joints=seed))
    ctx.geometry = SimpleNamespace(depth=.03, opening=lambda diameter: ([180., 170., 190.], .045),
                                   tip_poses=lambda _: [([-.02, 0., 0.], None), ([.02, 0., 0.], None)])
    ctx.tomato_obstacles = SimpleNamespace(for_target=lambda ref: (None, [], []))
    frame = SimpleNamespace(t_map_camera=np.eye(4), metadata={"sweep_diagnostics": {}})
    fruits = [dict(centre=np.array([0., y, z]), front=y-.02, diameter=.04,
                   depth_support_fraction=1.) for y, z in ((.05, -.12), (.18, -.08))]
    options = [(f, dict(detection_index=i, centre_world=f["centre"])) for i, f in enumerate(fruits)]

    result = ctx.choose_fruit(frame, dict(joints=[0.] * 3, y_m=0., z_m=.005),
                              options, fruits, fruits, None, False)

    assert result["fruit_index"] == 1
    assert result["plan"]["waypoints"][-1]["z_m"] == pytest.approx(.038)
    evaluated = frame.metadata["sweep_diagnostics"]["fruit_selection"]["evaluated"]
    assert evaluated[0]["detection_index"] == 0
    assert "entry_Z_outside_bounds" in evaluated[0]["rejected"]


@pytest.mark.parametrize("ripe, already_tried, views_tried, expected_view", [
    (True, False, set(), True),
    (True, False, {-20.0}, False),
    (True, True, set(), False),
    (False, False, set(), False),
])
def test_ripe_shape_rejection_allows_one_checked_view(monkeypatch, ripe, already_tried,
                                                      views_tried, expected_view):
    from vision_pkg.grab import worker
    from vision_pkg.grab.node import GrabHarvest

    anchor = [0.02, 0.22, 0.05]
    ctx = worker.PlanningContext.__new__(worker.PlanningContext)
    ctx.cfg = dict(reobserve_on_fruit_shape_error=True, completed_fruit_gate_m=0.01,
                   truss_member_gate_m=0.1)
    ctx.robot = {"target": {"camera_to_end_effector": np.eye(4)}}
    ctx.reobserve_anchor = lambda *_: np.array(anchor)
    frame = SimpleNamespace(metadata={}, t_map_camera=np.eye(4), detections=[
        dict(class_name="tomato", center=[10, 10], mask=True, ripeness={"is_ripe": ripe}),
    ])

    def invalid_shape(*_):
        raise worker.FruitShapeError("fruit sphere residual 4.2 mm exceeds limit")

    monkeypatch.setattr(worker, "fit_fruit", invalid_shape)
    tracker = dict(joints=[0, 0, 0], y_m=0.0, z_m=0.0)
    control = dict(target_group={"box": [0, 0, 20, 20]}, tracker=tracker)
    result = ctx.analyse(frame, control, [anchor], [], deferred=[anchor] if already_tried else [])
    jobs, finished = [], []
    node = SimpleNamespace(
        cfg=dict(maximum_reobservations=0, reobserve_angles_deg=[20.0, -20.0],
                 no_ripe_confirm_frames=3),
        truss_centres=[], truss_center_world=None, truss_side_origin_world=None, replan_target_world=None,
        last_no_ripe_stamp=None, no_ripe_frames=0,
        control=control, view_angles_tried=views_tried, front_camera=None,
        ee={"degrees": [180., 150., 210.]}, ee_received=math.inf, session_token=("s", 1, 1),
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
        begin_view_search_return=finished.append, planning_frame=lambda: frame,
        submit=lambda *args: jobs.append(args), change=lambda *_: None,
    )
    node.reobserve = lambda *args, **kwargs: GrabHarvest.reobserve(node, *args, **kwargs)
    GrabHarvest.observe_result(node, result, 1.0)
    if not ripe:
        assert not jobs and not finished and node.no_ripe_frames == 1
    elif expected_view:
        assert jobs[0][0] == "orbit"
        assert jobs[0][5:8] == (anchor, None, [20.0, -20.0])
        assert jobs[0][-1] is None  # Approximate anchor cannot exclude any obstacle.
        assert not finished
    else:
        assert not jobs
        assert len(finished) == 1


@pytest.mark.parametrize(("registered", "picked", "x_m", "depth_m"), [
    (True, True, 0.0, 1.0),
    (False, True, 0.0, 1.0),
    (True, False, 0.0, 1.0),
    (True, True, 0.3, 1.0),
    (True, True, 0.0, np.nan),
])
def test_empty_truss_after_harvest_requires_a_confirmed_pick_and_visible_region(
    registered, picked, x_m, depth_m,
):
    from vision_pkg.grab import worker
    from vision_pkg.grab.node import GrabHarvest

    ctx = worker.PlanningContext.__new__(worker.PlanningContext)
    ctx.cfg = {"maximum_diameter_m": 0.08, "minimum_valid_depth_fraction": 0.3}
    ctx.robot = {"target": {"camera_to_end_effector": np.eye(4)}}
    centre = [x_m, 0.0, 0.2]
    frame = SimpleNamespace(
        metadata={"registered_pose": registered}, t_map_camera=np.eye(4),
        detections=[], depth=np.full((480, 640), depth_m), intr=(400.0, 400.0, 320.0, 240.0),
    )
    result = ctx.analyse(frame, {}, [centre], [centre] if picked else [])
    if not (registered and picked and x_m == 0.0 and np.isfinite(depth_m)):
        assert result["reason"] == "ripeness_or_visibility_unknown"
        return

    assert result["reason"] == "no_visible_fruit_after_harvest"
    finished = []
    node = SimpleNamespace(
        truss_centres=[], truss_center_world=None, replan_target_world=None,
        cfg={"no_ripe_confirm_frames": 5}, no_ripe_frames=0, last_no_ripe_stamp=None,
        begin_exhausted_reset=finished.append, deferred_fruits_by_view={},
    )
    for stamp in (1, 2, 2, 3, 4):
        GrabHarvest.observe_result(node, result, stamp)
    assert not finished
    GrabHarvest.observe_result(node, result, 5)
    assert finished == ["no remaining ripe fruit observed in 5 frames"]
    requested = []
    node.deferred_fruits_by_view = {0.0: [centre], 20.0: []}
    node.reobserve = requested.append
    GrabHarvest.observe_result(node, result, 6)
    assert len(finished) == 1
    assert requested == ["no remaining ripe fruit observed in 6 frames; fruit missed at a previous view"]


@pytest.mark.parametrize(("angles", "blocked"), [([20., -20.], 20.), ([20., -20.], None),
                                                ([35., -12.], None)])
def test_choose_reachable_view_with_more_visible_space(monkeypatch, angles, blocked):
    from arm_controller_pkg.modules import patrol_view
    from vision_pkg.grab import worker

    context = worker.PlanningContext.__new__(worker.PlanningContext)
    context.solver = SimpleNamespace(limits=[(-1, 1)] * 3)
    context.cfg = {}
    context.robot = {"target": {}}
    context.geometry = None
    context.tomato_obstacles = SimpleNamespace(for_target=lambda ref: (None, [], []))
    frame = SimpleNamespace(metadata={"sweep_diagnostics": {}})

    def orbit(solver, q, y, z, target, centre, front, angle, config):
        if angle == blocked:
            raise ValueError("hook_view_unreachable: joint_limit")
        return [[math.radians(angle), 0, 0]]

    def camera_pose(solver, q, *args, **kwargs):
        camera = np.eye(4)
        camera[0, 3] = q[0]
        return camera

    monkeypatch.setattr(patrol_view, "orbit", orbit)
    monkeypatch.setattr(patrol_view, "camera_pose", camera_pose)
    monkeypatch.setattr(worker, "certify_waypoints", lambda *args, **kwargs: None)
    def view_openings(tree, camera, centre, radius):
        if angles[0] == 35.:
            return .004, .010 if camera[0, 3] > 0 else .004
        return (.02, .004) if camera[0, 3] < 0 else (0., 0.)

    monkeypatch.setattr(context, "view_openings", view_openings)
    result = context.choose_view(
        frame, [0, 0, 0], 0, 0, [0, 0.2, 0], None, angles, [180] * 3, None,
    )
    assert result["angle_deg"] == angles[1]
    diagnostic = frame.metadata["sweep_diagnostics"]["view_selection"]
    assert diagnostic["selected_angle_deg"] == angles[1]
    if blocked is not None:
        assert diagnostic["evaluated"][0]["rejected"].endswith("joint_limit")


def test_view_checks_interior_rail_positions_before_using_parallel_motion(geometry):
    from scipy.spatial import cKDTree
    from arm_controller_pkg.modules.joint_path import JointPath
    from vision_pkg.grab.planner import certify_view_y

    # At the midpoint arm pose, a point lies halfway along the Y stroke.
    # Either fixed rail endpoint clears, and the rail can also move first.
    solver = SimpleNamespace(lengths=[.18, 0., .18, 0.],
                             forward_kinematics=lambda q: [q[0], 0., 0.])
    path = JointPath([0., 0., 0.], [[.08, 0., 0.]], [(-1., 1.)] * 3)
    angles = [180., 180., 180.]
    tip, _ = next(geometry.tip_poses(angles))
    obstacle = tip + [.04, .025, 0.]
    source = dict(class_name="main-stem")
    frame = SimpleNamespace(metadata={"tomato_sweep": (cKDTree([obstacle]), [source], [])})
    args = (frame, path, 0., .05, 0., solver, geometry, angles,
            {"camera_reference_yaw_deg": 0.}, dict(clearance_margin_m=.001, j3_to_horn_m=[0., 0., 0.]))
    with pytest.raises(ValueError, match="Y-assisted view sweep occupied"):
        certify_view_y(*args, order="parallel")
    certify_view_y(*args, order="before")


def test_failed_front_entry_considers_side_view_once_and_uses_new_camera_view(monkeypatch):
    from vision_pkg.grab.node import GrabHarvest

    import time
    monkeypatch.setattr(time, "monotonic", lambda: 10.0)
    tracker = dict(joints=[0., 0., 0.], y_m=.1, z_m=.2)
    calls = []
    target = [.1, .5, .2]
    node = SimpleNamespace(
        control={"tracker": tracker}, planning_frame=lambda: object(),
        front_decided=True, front_return_needed=False, front_reference=None, front_camera=None,
        front_direct_pending=False, alternative_probe_used=True, entry_replans=1,
        entry_retry_view_pending=True, replan_target_world=target, selected_world=target,
        truss_side_origin_world=None, side_retry_anchors=[], view_angles_tried=set(),
        ee={"degrees": [180., 170., 190.]}, ee_received=9.9, fruit_reference=None,
        cfg={"reobserve_angles_deg": [20., -20.], "entry_retry_view_angles_deg": [30., -40.],
             "side_view_on_entry_retry": True},
        truss_centres=[], excluded=[], deferred_fruits=[], prefer_front=False,
        submit=lambda *args: calls.append(args), get_logger=lambda: SimpleNamespace(info=lambda _: None),
    )
    GrabHarvest.submit_observation(node)
    assert node.observation_op == "entry_retry_view"
    assert calls[-1][0] == "orbit" and calls[-1][5] == target and calls[-1][-1] is True
    assert calls[-1][7] == [30., -40.]
    GrabHarvest.submit_observation(node)
    assert calls[-1][0] == "analyse" and calls[-1][-1] is False
    node.front_camera = np.eye(4)
    GrabHarvest.submit_observation(node)
    assert calls[-1][3] == [target] and calls[-1][-1] is True


def test_front_axis_tries_direct_entry_before_orbit():
    from vision_pkg.grab.node import GrabHarvest

    target = [.1, .5, .2]
    calls = []
    node = SimpleNamespace(
        control={"tracker": {}}, planning_frame=lambda: object(),
        front_decided=True, front_return_needed=False, front_reference={"members": [target]},
        front_direct_pending=True, replan_target_world=None, excluded=[], deferred_fruits=[],
        submit=lambda *args: calls.append(args), observation_capture_stamp=10.,
        front_log=lambda *args, **kwargs: calls.append((args, kwargs)),
        observe_result=lambda *args: calls.append(args),
    )
    GrabHarvest.submit_observation(node)
    assert node.observation_op == "front_direct"
    assert calls[-1][0] == "analyse"
    assert calls[-1][3] == [target]
    assert calls[-1][-1] is True
    result = {"fruit_index": 0, "plan": {
        "easy_entry": False, "minimum_clearance_m": .002, "entry_travel_m": .10,
    }}
    GrabHarvest.consume_observation(node, result)
    assert calls[-1] == (result, 10.)
    assert not node.front_direct_pending


def test_front_scene_at_side_view_can_plan_for_opposite_fruit(monkeypatch):
    from vision_pkg.grab import worker

    context = worker.PlanningContext.__new__(worker.PlanningContext)
    context.cfg = dict(front_truss={}, truss_member_gate_m=.1, entry_strict_association_gate_m=.035,
                       completed_fruit_gate_m=.01, entry_target_association_ambiguity_m=.006,
                       deferred_fruit_gate_m=.02)
    context.gap_axis_camera = lambda _: [1., 0., 0.]
    left, right = [-.04, 0., .2], [.04, 0., .2]
    monkeypatch.setattr(worker.front_truss, "locked_indices", lambda *_: {0, 1})
    monkeypatch.setattr(worker.front_truss, "world_side",
                        lambda point, *_: "left" if point[0] < 0 else "right")
    monkeypatch.setattr(worker, "fit_fruit", lambda _, d, *__:
                        dict(centre=np.asarray(d["xyz"]), diameter=.04))
    context.choose_fruit = lambda _, tracker, candidates, *args, **kwargs: {
        "plan": {}, "indices": [reference["detection_index"] for _, reference in candidates],
    }
    class Camera(tuple):
        def project(self, _):
            return [0., 0.]

    frame = SimpleNamespace(metadata={}, t_map_camera=np.eye(4), stamp=1.,
                            intr=Camera((300., 300.)))
    frame.detections = [
        dict(class_name="tomato", xyz=point, ripeness={"is_ripe": True}) for point in (left, right)
    ]
    control, reference = {"tracker": {}}, {"members": [left, right]}
    assert context.front_scene(frame, control, reference, "left", None, [], [left],
                               None)["reason"] == "no_entry_path"
    result = context.front_scene(frame, control, reference, "left", -20., [], [left], None)
    assert result["indices"] == [1]


def test_entry_retry_prefers_an_easy_alternative_once():
    from vision_pkg.grab.node import GrabHarvest

    target = [.1, .5, .2]
    calls = []
    node = SimpleNamespace(
        control={"tracker": {}}, planning_frame=lambda: object(),
        front_decided=True, front_return_needed=False, front_reference=None,
        front_direct_pending=False, front_outbound=None, front_camera=None,
        entry_replans=1, replan_target_world=target, alternative_probe_used=False,
        entry_retry_view_pending=True, truss_centres=[target], excluded=[], deferred_fruits=[],
        submit=lambda *args: calls.append(args), observation_capture_stamp=10.,
        front_log=lambda *args, **kwargs: None,
        observe_result=lambda *args: calls.append(args),
    )
    GrabHarvest.submit_observation(node)
    assert node.observation_op == "alternate_fruit"
    assert calls[-1][-1] == target
    result = {"fruit_index": 1, "plan": {
        "easy_entry": True, "minimum_clearance_m": .004, "entry_travel_m": .10,
    }}
    GrabHarvest.consume_observation(node, result)
    assert calls[-1] == (result, 10.)
    assert node.alternative_probe_used and node.replan_target_world is None
    assert not node.entry_retry_view_pending and node.entry_replans == 0


@pytest.mark.parametrize("margin", [0.0, 0.001])
def test_side_retry_prefers_short_view_and_checks_motion_with_target_present(monkeypatch, margin):
    from arm_controller_pkg.modules import patrol_view
    from vision_pkg.grab import worker

    context = worker.PlanningContext.__new__(worker.PlanningContext)
    context.solver = SimpleNamespace(limits=np.array([(-1, 1)] * 3))
    context.cfg = {"clearance_margin_m": margin}
    context.robot = {"target": {}}
    context.geometry = None
    obstacle = object()
    context.tomato_obstacles = SimpleNamespace(
        for_target=lambda ref=None, **_: (obstacle if ref is None else None, [], [])
    )
    frame = SimpleNamespace(metadata={"sweep_diagnostics": {}})

    def verify_sweep(frame, *_, **__):
        assert frame.metadata["tomato_sweep"][0] is obstacle

    monkeypatch.setattr(patrol_view, "orbit",
                        lambda *args: [[math.radians(args[-2]), 0., 0.]])
    monkeypatch.setattr(patrol_view, "camera_pose", lambda *_, **__: np.eye(4))
    monkeypatch.setattr(worker, "certify_waypoints", verify_sweep)
    target = {"diameter_m": .04}
    result = context.choose_view(frame, [0., 0., 0.], 0., 0., [0., .2, 0.], None,
                                 [20., -12.], [180.] * 3, target, entry_retry=True)
    assert result["angle_deg"] == -12.


def test_side_frame_uses_registered_truss_position_instead_of_old_box(monkeypatch):
    from vision_pkg.grab import worker

    context = worker.PlanningContext.__new__(worker.PlanningContext)
    context.cfg = dict(require_ripe=True, truss_member_gate_m=.1, completed_fruit_gate_m=.01)
    context.gap_axis_camera = lambda _: [1., 0., 0.]
    near = [0., 0., .2]
    detections = [
        dict(class_name="tomato", center=[150, 90], xyz=near, ripeness={"is_ripe": True}),
        dict(class_name="tomato", center=[10, 10], xyz=[.4, .2, .2], ripeness={"is_ripe": True}),
    ]
    monkeypatch.setattr(worker, "fit_fruit", lambda _, d, *__:
                        dict(centre=np.array(d["xyz"]), diameter=.04))
    context.choose_fruit = lambda _, tracker, candidates, *args, aligned_entry: {
        "indices": [reference["detection_index"] for _, reference in candidates],
        "aligned": aligned_entry,
    }
    frame = SimpleNamespace(metadata={}, detections=detections,
                            t_map_camera=np.eye(4), stamp=1.)
    control = {"target_group": {"box": [0, 0, 20, 20]}, "tracker": {}}
    result = context.analyse(frame, control, [near], [], side_view=True)
    assert result["indices"] == [0]
    assert result["aligned"]


@pytest.mark.parametrize(("off_mask_fit", "filter_red"),
                         [(False, False), (True, False), (False, True)])
def test_metric_sphere_fit(geometry, monkeypatch, off_mask_fit, filter_red):
    from vision_pkg.grab import geometry as grab_geometry
    from vision_pkg.cutting.camera import CameraModel
    import pyrealsense2 as rs

    intr = rs.intrinsics()
    intr.width = 320
    intr.height = 240
    intr.fx = 300
    intr.fy = 300
    intr.ppx = 159.5
    intr.ppy = 119.5
    intr.model = rs.distortion.none
    intr.coeffs = [0.0] * 5
    camera = CameraModel(intr)
    v, u = np.indices((240, 320))
    rays = np.stack(((u - 159.5) / 300, (v - 119.5) / 300, np.ones_like(u)), axis=-1)
    centre = np.array([0.002, 0.012, 0.17])
    radius = 0.027
    aa = np.sum(rays * rays, axis=-1)
    bb = -2 * np.sum(rays * centre, axis=-1)
    cc = centre @ centre - radius**2
    discriminant = bb * bb - 4 * aa * cc
    mask = discriminant > 0
    depth = np.full((240, 320), np.nan)
    depth[mask] = (-bb[mask] - np.sqrt(discriminant[mask])) / (2 * aa[mask])
    if off_mask_fit:
        solve = grab_geometry.least_squares

        def fake_fit(residual, seed, **kwargs):
            if len(seed) == 4:
                # Small residual alone would accept this centre 90 pixels to the right.
                return SimpleNamespace(x=np.r_[centre + [.05, 0., 0.], radius],
                                       fun=np.zeros(16))
            return solve(residual, seed, **kwargs)

        monkeypatch.setattr(grab_geometry, "least_squares", fake_fit)
    frame = SimpleNamespace(depth=depth, intr=camera)
    detection = dict(mask=mask)
    if filter_red:
        # A detector polygon includes a white foreground object next to the fruit.
        finger = (u >= 201) & (u <= 219) & (v >= 118) & (v <= 169) & ~mask
        depth[finger] = 0.125
        frame.rgb = np.zeros((*mask.shape, 3), dtype=np.uint8)
        frame.rgb[finger] = (220, 220, 220)
        frame.rgb[mask & (u < 160)] = (0, 0, 210)
        frame.rgb[mask & (u >= 160)] = (35, 0, 210)
        detection = dict(mask=mask | finger)
        red_cfg = dict(geometry.cfg, ripe_surface_hsv=dict(hue_low_max=10, hue_high_min=170,
                                                           min_saturation=65, min_value=56))
        red = grab_geometry.red_surface_mask(frame, red_cfg)
        filtered = grab_geometry.surface_detection(detection, red)
        np.testing.assert_array_equal(filtered["mask"], mask)
        assert detection["mask"][finger].all()
        detection = filtered
    result = fit_fruit(frame, detection, geometry.cfg)
    assert np.linalg.norm(result["centre"] - centre) < 0.002
    assert result["sphere_radius_m"] == pytest.approx(radius, abs=0.002)
    visible_x = rays[:, :, 0][mask] * depth[mask]
    low, high = np.percentile(visible_x, [2, 98])
    assert result["diameter"] == pytest.approx(high - low, abs=0.002)
    assert result["centre_method"] == ("mask_anchored_sphere" if off_mask_fit else "free_sphere")
    u_fit, v_fit = np.rint(result["centre_pixel"]).astype(int)
    assert mask[v_fit, u_fit]


@pytest.fixture
def controller(monkeypatch):
    import rclpy
    import ee_grab_pkg.node as module

    owned = not rclpy.ok()
    if owned:
        rclpy.init(args=[])
    node = module.Gripper()
    node.sim = False
    currents = [0.0, 0.0, 0.0]

    def rpc(path, operation, **fields):
        if operation == "sample":
            return dict(
                fault=None,
                axes=[
                    dict(degree=v, current_ma=c)
                    for v, c in zip(node.position, currents)
                ],
            )
        return dict(accepted=True)

    monkeypatch.setattr(module, "request", rpc)
    node.enabled = True
    node.started = module.time.monotonic()
    node.command = (
        dict(op="move", degrees=node.position.tolist(), token="test"),
        module.time.monotonic(),
    )
    yield node, currents, module
    node.destroy_node()
    if owned:
        rclpy.shutdown()


def test_short_load_is_permitted(controller):
    node, currents, module = controller
    currents[1] = 400.0
    node.tick()
    assert node.fault is None
    currents[1] = 0.0
    node.tick()
    assert node.fault is None and node.overload_since is None


def test_active_ee_feedback_loss_is_confirmed_after_five_seconds(controller, monkeypatch):
    node, _, module = controller
    now = [module.time.monotonic()]
    calls = []

    def rpc(path, operation, **fields):
        calls.append(operation)
        if operation == "sample":
            raise module.CorruptSyncRead("simulated missing packet")
        return {"held": True}

    monkeypatch.setattr(module, "request", rpc)
    monkeypatch.setattr(module.time, "monotonic", lambda: now[0])
    node.tick()
    now[0] += 4.9
    node.tick()
    assert not node.measured_valid and node.fault is None
    assert calls == ["sample", "sample"]
    now[0] += .2
    node.tick()
    assert "EE feedback did not recover" in node.fault
    assert calls[-2:] == ["sample", "stop"] and not node.enabled


def test_ee_waits_for_arm_socket_before_enable(controller, monkeypatch):
    node, _, module = controller
    node.enabled = False
    node.command = None
    calls = []
    now = [module.time.monotonic()]
    socket_ready = False

    def rpc(path, operation, **fields):
        calls.append(operation)
        if not socket_ready:
            raise FileNotFoundError(path)
        return dict(fault=None, axes=[dict(degree=v, current_ma=0.) for v in node.position])

    monkeypatch.setattr(module, "request", rpc)
    monkeypatch.setattr(module.time, "monotonic", lambda: now[0])
    for _ in range(4):
        node.tick()
        now[0] += .5
    assert not node.measured_valid and node.fault is None
    assert calls == ["sample"] * 4
    socket_ready = True
    node.tick()
    assert node.measured_valid and node.fault is None and not node.enabled
    assert node.reason == "waiting_for_explicit_enable"


def test_ee_still_requests_hold_when_enable_reply_is_lost(controller, monkeypatch):
    node, _, module = controller
    node.enabled = False
    node.command = (dict(op="enable", token="test"), module.time.monotonic())
    calls = []

    def rpc(path, operation, **fields):
        calls.append(operation)
        if operation == "sample":
            return dict(fault=None, axes=[dict(degree=v, current_ma=0.) for v in node.position])
        if operation == "enable":
            raise TimeoutError("enable reply lost")
        return dict(held=True)

    monkeypatch.setattr(module, "request", rpc)
    node.tick()
    assert calls == ["sample", "enable", "stop"]
    assert node.fault == "enable reply lost" and not node.transport_may_be_enabled


def test_persistent_overload_holds(controller):
    node, currents, module = controller
    currents[1] = 400.0
    node.overload_since = module.time.monotonic() - 1
    node.tick()
    assert node.fault == "persistent gripper overcurrent" and not node.enabled


def test_frozen_motor_is_detected(controller):
    node, _, module = controller
    node.command = (
        dict(op="move", degrees=[180, 160, 200], token="test"),
        module.time.monotonic(),
    )
    node.progress_time = module.time.monotonic() - 3
    node.tick()
    assert node.fault == "gripper stalled"


@pytest.mark.parametrize("axis, requested, backoff", [(0, 200., -4.), (1, 170., -4.), (2, 200., 4.)])
def test_ee_stall_backoff_only_moves_affected_axis(controller, monkeypatch, axis, requested, backoff):
    from std_msgs.msg import String

    node, currents, module = controller
    node.cfg["stall_backoff_deg"] = 4.0
    initial = node.position.copy()
    degrees = initial.copy()
    degrees[axis] = requested
    sent = []

    def rpc(path, operation, **fields):
        if operation == "sample":
            return dict(fault=None, axes=[dict(degree=a, current_ma=c)
                        for a, c in zip(node.position, currents)])
        if operation == "enable":
            return dict(degrees=node.position.tolist())
        if operation == "move":
            sent.append(fields["degrees"])
            node.position = np.array(fields["degrees"])
        return dict(accepted=True)

    monkeypatch.setattr(module, "request", rpc)
    tick_time = [module.time.monotonic()]
    monkeypatch.setattr(module.time, "monotonic", lambda: tick_time[0])
    node.command = (dict(op="move", degrees=degrees.tolist(), token="test"), tick_time[0])
    node.progress_time = tick_time[0] - node.cfg["stall_sec"] - 0.1
    currents[axis] = 120.0
    node.tick()
    assert node.stall_direction is not None and not node.enabled and not sent
    node.tick()
    command = dict(op="recover_stall", ee_boot=node.owner, token="recovery")
    for i in range(22):
        tick_time[0] += .1
        node.receive(String(data=json.dumps(dict(command, stamp=node.get_clock().now().nanoseconds / 1e9))))
        if i == 12:
            assert node.fault is not None and not node.done
            currents[axis] = 40.0
        node.tick()
    target = initial.copy()
    target[axis] += backoff
    assert np.asarray(sent[-1]) == pytest.approx(target)
    assert node.done and node.fault is None and not node.enabled


def test_lost_command_holds(controller):
    node, _, module = controller
    node.command = (node.command[0], module.time.monotonic() - 1)
    node.tick()
    assert not node.enabled and node.reason == "command_expired"


def test_real_grasp_needs_current_calibration(controller):
    node, _, module = controller
    # The workspace YAML may enable calibration for a commissioned setup;
    # force the uncalibrated branch explicitly so this remains a guard test.
    node.cfg["force_calibration_valid"] = False
    from std_msgs.msg import String
    import json

    node.receive(
        String(
            data=json.dumps(
                dict(
                    stamp=node.get_clock().now().nanoseconds / 1e9,
                    op="grasp",
                    ee_boot=node.owner,
                    token="uncalibrated",
                    degrees=[180., node.limits[1, 1], node.limits[2, 0]],
                )
            )
        )
    )
    assert (
        node.fault == "contact current requires dummy-fruit calibration"
        and not node.enabled
    )


def test_one_finger_contact_does_not_finish(controller):
    node, currents, module = controller
    node.command = (
        dict(op="grasp", degrees=[180, 192, 168], token="test"),
        module.time.monotonic(),
    )
    node.contact[1] = True
    currents[1] = 150.0
    node.tick()
    assert not node.done


def test_other_finger_at_close_limit_finishes_as_no_contact(controller):
    node, _, module = controller
    now = module.time.monotonic()
    close = [180., node.limits[1, 1], node.limits[2, 0]]
    node.command = (dict(op="grasp", degrees=close, token="test"), now)
    node.contact[1] = True
    node.hold_target[1] = close[1] - 1.
    node.contact_position[1] = close[1] - 4.
    node.goal[:] = [close[0], node.hold_target[1], close[2]]
    node.position[:] = [close[0], node.contact_position[1], close[2]]
    node.stable_since = now - node.cfg["grasp_stable_sec"] - 0.1

    node.tick()

    assert node.done and node.reason == "grasp_no_contact"
    assert node.goal[1] == node.hold_target[1]


def test_roll_retarget_keeps_contact_and_waits_for_measured_roll(controller, monkeypatch):
    from std_msgs.msg import String

    node, _, module = controller
    now = module.time.monotonic()
    monkeypatch.setattr(module.time, "monotonic", lambda: now)
    close = [180., node.limits[1, 1], node.limits[2, 0]]
    token = "twisting"
    node.token = token
    node.command = (dict(op="grasp", token=token, degrees=close), now)
    node.position = np.array([180., close[1] - 4., close[2] + 4.])
    node.goal = node.position.copy()
    for finger in (1, 2):
        node.contact[finger] = True
        node.contact_position[finger] = float(node.position[finger])
        node.hold_target[finger] = float(node.goal[finger])
    node.retighten_steps[1] = 1
    node.done = True
    node.stable_since = now - 2.

    def renew():
        node.receive(String(data=json.dumps(dict(
            stamp=node.get_clock().now().nanoseconds / 1e9,
            ee_boot=node.owner, token=token, op="grasp",
            degrees=[210., *close[1:]],
        ))))

    retain = node.hold_target[1:].copy()
    renew()
    now += 0.1
    node.tick()
    assert node.enabled and node.fault is None and not node.done
    assert node.goal[0] > 180.
    assert node.hold_target[1:] == retain and node.goal[1:].tolist() == retain
    assert node.retighten_steps[1] == 1 and all(node.contact[1:])
    node.position[0] = node.goal[0] = 210.
    node.tick()
    node.cfg["grasp_stable_sec"] = 1.0
    now += node.cfg["stable_sec"] + .01
    renew()
    node.tick()
    assert node.done and node.fault is None and node.token == token


def test_fast_finger_closing_slows_independently_on_contact(controller, monkeypatch):
    node, currents, module = controller
    now = module.time.monotonic()
    node.cfg.update(grasp_close_speed_deg_s=18., grasp_contact_speed_deg_s=8.)
    node.command = (dict(op="grasp", degrees=[180., node.limits[1, 1], node.limits[2, 0]],
                         token="test"), now)
    node.last = now - .11
    node.velocity[:] = [0., 18., -18.]
    currents[1] = node.cfg["contact_current_ma"]
    monkeypatch.setattr(module.time, "monotonic", lambda: now)
    before = node.goal.copy()
    node.tick()
    assert node.goal[1:] - before[1:] == pytest.approx([.8, -1.8])
    assert not node.done and not any(node.contact)


def test_release_return_waits_for_both_fingers_not_roll():
    from vision_pkg.grab.node import GrabHarvest

    node = SimpleNamespace(
        ee_command=dict(token="release", degrees=[180., 150., 210.]),
        ee=dict(token="release", degrees=[239., 150., 209.5], done=False),
        ee_received=time.monotonic(),
        ee_arrival_deg=1.0,
    )
    node.ee_feedback_current = lambda: GrabHarvest.ee_feedback_current(node)
    assert GrabHarvest.release_fingers_open(node)
    assert not GrabHarvest.ee_done(node)
    node.ee["degrees"][2] = 208.
    assert not GrabHarvest.release_fingers_open(node)
    node.ee["degrees"][2] = 210.
    node.ee["token"] = "old"
    assert not GrabHarvest.release_fingers_open(node)


def test_fast_roll_waits_for_measured_motion_when_command_is_ahead(controller, monkeypatch):
    node, _, module = controller
    now = module.time.monotonic()
    monkeypatch.setattr(module.time, "monotonic", lambda: now)
    node.command_lead_deg = 6.
    node.cfg["speed_deg_s"] = 20.
    node.goal[0] = 185.5
    node.velocity[0] = 20.
    node.last = now - .11
    node.command = (dict(op="move", degrees=[240., *node.position[1:]], token="roll"), now)
    node.tick()
    assert node.fault is None and node.goal[0] == pytest.approx(186.)
    node.position[0] = 183.
    now += .1
    node.tick()
    assert node.fault is None and node.goal[0] == pytest.approx(188.)


@pytest.mark.parametrize("finger,close_sign", [(1, 1), (2, -1)])
def test_contact_hold_and_bounded_retightening(controller, monkeypatch, finger, close_sign):
    from std_msgs.msg import String

    node, currents, module = controller
    now = module.time.monotonic()
    monkeypatch.setattr(module.time, "monotonic", lambda: now)
    other = 3 - finger
    close = [180., node.limits[1, 1], node.limits[2, 0]]
    id_at_contact = "grab-during-retreat"

    def refresh(op="grasp", token=id_at_contact, degrees=close):
        nonlocal now
        now += 0.1
        node.receive(String(data=json.dumps(dict(
            stamp=node.get_clock().now().nanoseconds / 1e9, op=op,
            ee_boot=node.owner, token=token, degrees=degrees))))
        node.tick()
        assert node.fault is None

    # Limit the remaining closing travel to less than two full increments.
    node.cfg["contact_confirm_sec"] = 0.15
    node.goal[finger] = close[finger] - close_sign * 2.2
    node.position[:] = node.goal
    currents[finger] = 260.
    for _ in range(4):
        refresh()
    latched = node.hold_target[finger]
    assert node.contact[finger] and not node.contact[other]
    assert latched != node.contact_position[finger]  # keeps the commanded preload
    node.position[finger] -= close_sign * 2.
    currents[finger] = 30.
    for _ in range(6):
        refresh()
    assert node.goal[finger] == latched and node.retighten_steps[finger] == 0

    currents[other] = 260.
    currents[finger] = 100.  # drift alone is insufficient
    for _ in range(15):
        refresh()
    assert node.done and node.contact[other] and node.goal[finger] == latched
    other_target = node.goal[other]
    currents[finger] = 30.
    node.position[finger] = node.contact_position[finger]  # low current alone
    for _ in range(6):
        refresh()
    assert node.retighten_steps[finger] == 0
    node.position[finger] -= close_sign * 2.
    for _ in range(30):
        before = node.goal[finger]
        refresh()
        assert node.done and node.goal[other] == other_target
        assert 0 <= close_sign * (node.goal[finger] - before) <= 0.20001
    assert node.retighten_steps[finger] == 2 and node.retighten_steps[other] == 0
    assert node.goal[finger] == pytest.approx(close[finger])
    refresh("move", "open-over-net", node.initial.tolist())
    assert not any(node.contact) and node.hold_target[finger] is None
    assert close_sign * (close[finger] - node.goal[finger]) > 0


def test_old_ee_boot_cannot_start(controller):
    node, _, _ = controller
    from std_msgs.msg import String
    import json

    previous = node.command
    node.receive(
        String(
            data=json.dumps(
                dict(
                    stamp=node.get_clock().now().nanoseconds / 1e9,
                    op="enable",
                    token="old",
                    ee_boot="previous_process",
                )
            )
        )
    )
    assert node.command is previous


def test_flat_depth_is_not_forced_into_supported_fruit_size(geometry):
    from vision_pkg.cutting.camera import CameraModel
    import pyrealsense2 as rs
    import cv2

    intr = rs.intrinsics()
    intr.width = 320
    intr.height = 240
    intr.fx = 300
    intr.fy = 300
    intr.ppx = 159.5
    intr.ppy = 119.5
    intr.model = rs.distortion.none
    intr.coeffs = [0.0] * 5
    mask = np.zeros((240, 320), np.uint8)
    cv2.circle(mask, (160, 120), 16, 1, -1)
    frame = SimpleNamespace(depth=np.full((240, 320), 0.15), intr=CameraModel(intr))
    with pytest.raises(ValueError, match="curvature"):
        fit_fruit(frame, dict(mask=mask), geometry.cfg)


@pytest.mark.parametrize("front_mode", [False, True])
def test_retry_prefers_fruit_side_and_extends_rail_for_joint_limit(monkeypatch, front_mode):
    from arm_controller_pkg.modules import patrol_view
    from vision_pkg.grab import worker

    context = worker.PlanningContext.__new__(worker.PlanningContext)
    context.solver = SimpleNamespace(
        limits=np.array([[-1., 1.]] * 3),
        wrap=lambda a: (a + math.pi) % (2 * math.pi) - math.pi,
    )
    context.cfg = dict(view_stage_step_m=.02, view_stage_speed_m_s=.04)
    context.robot = {"target": {}}
    context.geometry = None
    context.tomato_obstacles = SimpleNamespace(for_target=lambda *_, **__: (None, [], []))
    context.view_stage_candidates = lambda y, extended=False: (
        [y, y-.06, y-.08] if extended else [y, y-.06], {"settle_sec": .2},
    )
    checked = []
    context.certify_view_rail = lambda _, __, y, goal, *a, **k: checked.append((y, goal)) or "parallel"
    monkeypatch.setattr(worker, "certify_waypoints", lambda *_, **__: None)
    monkeypatch.setattr(patrol_view, "camera_pose", lambda *_, **__: np.eye(4))

    def orbit(solver, q, y, z, target, centre, front, angle, cfg):
        assert cfg["view_start_y_m"] == pytest.approx(.2)
        np.testing.assert_array_equal(front, np.eye(4))
        if angle < 0 and y > .13:
            raise ValueError("hook_view_unreachable: joint_limit")
        return [[math.radians(angle), 0., 0.]]

    monkeypatch.setattr(patrol_view, "orbit", orbit)
    frame = SimpleNamespace(metadata={"sweep_diagnostics": {}})
    result = context.choose_view(
        frame, [0., 0., 0.], .2, .25, [0., .2, 0.], np.eye(4).tolist() if front_mode else None,
        [12., -20.], [180.] * 3, None, front_mode=front_mode, entry_retry=not front_mode,
        side_reference=dict(point=[-.04, .2, 0.], origin=[0., .2, 0.]),
    )
    assert result["angle_deg"] == -20.
    assert result["y_m"] == pytest.approx(.12)
    assert checked[-1] == pytest.approx((.2, .12))
    diag = frame.metadata["sweep_diagnostics"]["view_selection"]
    assert diag["preferred_angle_sign"] == -1
    assert diag["evaluated"][1]["extended_rail_search"]


def test_missing_frame_preserves_truss_center_for_reobservation():
    from vision_pkg.grab.node import GrabHarvest

    centre = [.09, .60, .20]
    observed = []
    node = SimpleNamespace(
        truss_centres=[centre], truss_center_world=centre, truss_side_origin_world=centre,
        replan_target_world=None, no_ripe_frames=0, last_no_ripe_stamp=None,
        cfg={"side_view_on_entry_retry": True},
        reobserve=lambda *args, **kwargs: observed.append((args, kwargs)),
    )
    GrabHarvest.observe_result(node, {"reason": "ripeness_or_visibility_unknown",
                                      "truss_center_world": None}, 1.)
    assert node.truss_center_world == centre
    assert node.truss_side_origin_world == centre
    assert observed[0][0] == ("ripeness_or_visibility_unknown",)
