"""Specific regressions for geometry, observation validity and shared bus limits."""

from pathlib import Path
from types import SimpleNamespace
import json
import math
import struct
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
    worker.grasp_confidence, worker.deferred_fruits = "unconfirmed", []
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
    transitions = []
    supervisor.transition = lambda *args: transitions.append(args)

    supervisor.receive_grab_health(String(data=json.dumps(
        dict(stamp=10.0, boot_id="restarted", phase="WAIT_HANDOVER", session=None, cycle=None, request=None)
    )))
    assert transitions == [("HOLD", "grab process restarted; explicit recovery required", "HOLD")]


def test_entry_rechecks_only_frames_captured_after_measured_z_stop():
    from vision_pkg.grab.node import GrabHarvest

    jobs = []
    node = SimpleNamespace(
        arm_command={"purpose": "entry_z", "token": "z"},
        motion={"stamp": 15.0},
        control={"tracker": {"joints": [0., 1., 0.], "y_m": 0.1, "z_m": 0.15}},
        path_progress=lambda: None, arm_done=lambda: False, ee_done=lambda: True,
        entry_pending=False, entry_using_saved_route=False,
        frame=SimpleNamespace(stamp=14.9), last_processed=1.0, last_adapt_stamp=None,
        entry_job=None, entry_candidate=None, plan={}, selected_world=[0., 0., 0.2],
        ee={"degrees": [180.] * 3}, fruit_reference=None,
        cfg={"maximum_observation_age_sec": 0.6},
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
        planning_frame=lambda: node.frame,
        submit=lambda *args: jobs.append(args),
    )
    GrabHarvest.advance_entry(node, 1.0)
    assert not node.entry_pending and not jobs
    node.arm_done = lambda: True
    GrabHarvest.advance_entry(node, 1.1)
    assert node.entry_pending and node.entry_stop_stamp == 15.0 and not jobs
    node.frame.stamp = 15.01
    GrabHarvest.advance_entry(node, 1.2)
    assert jobs[0][0] == "entry" and jobs[0][-2] is True
    assert jobs[0][4]["z_m"] == 0.15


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


def test_roll_direction(geometry):
    from vision_pkg.grab.geometry import rotation_y

    # Viewed from camera towards tip (+Y), reducing raw roll turns right to up.
    point = rotation_y(math.radians(170 - 180)) @ np.array([1.0, 0, 0])
    assert point[2] > 0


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
        add=lambda frame: events.append("obstacles"), for_target=lambda reference: None)
    centre = np.array([0., 0., .2])
    ctx.match_entry_fruit = lambda *args: (0, {"centre": centre, "diameter": .05}, centre)
    plan = dict(centre_world=centre, gap_m=.055, diameter_m=.05, degrees=[225, 170, 190])
    tracker = dict(token="z1", joints=[0, 0, 0], y_m=0., z_m=.15)
    frame = SimpleNamespace(stamp=1., metadata={})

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
        if args[0] == "occupied":
            raise ValueError("occupied_sweep")
    monkeypatch.setattr(worker, "certify_waypoints", certify)
    def validate(frame, x, width):
        result = {"centre": [x, 0, .2]}
        ok = ctx.recheck_entry_candidate(frame, cached, result, tracker, cached["degrees"],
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
                           entry_last_seen_at=None, entry_last_checked_at=None,
                           cfg=dict(maximum_observation_age_sec=.6, entry_replan_shift_m=.005,
                                    entry_replan_z_tolerance_m=.010),
                           plan={"centre_world": [0., 0., .2]},
                           recent_target_visible=lambda *_: True,
                           get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**10)))
    def send(kind, scene, token, stamp):
        sender.send((kind, scene, token, stamp, [0., 0., .2]))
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
    finally:
        receiver.close()
        sender.close()


def test_rotation_orthogonal():
    r = tool_rotation(0.7, 100)
    assert np.allclose(r.T @ r, np.eye(3)) and np.linalg.det(r) > 0


@pytest.mark.parametrize(
    ("paths", "chosen", "order"),
    [
        ([(0.00371, 3.28), (0.00885, 3.27)], 0, [0]),
        ([(0.00029, 8), (0.00371, 3.28)], 1, [0, 1]),
        ([(0.005, 1), (0.0045, 6)], 1, [0, 1]),
        ([(None, 8), (0.00371, 3.28)], 1, [0, 1]),
        ([None, None, None, (0.004, 6)], 3, [0, 1, 2, 3]),
    ],
)
def test_fruit_selection_reuses_frame_and_bounds_comparisons(monkeypatch, paths, chosen, order):
    from vision_pkg.grab import worker

    worker_context = worker.PlanningContext.__new__(worker.PlanningContext)
    worker_context.cfg = {"clearance_margin_m": 0.001}
    worker_context.robot = {"target": {}}
    worker_context.solver = worker_context.geometry = None
    worker_context.tomato_obstacles = SimpleNamespace(for_target=lambda ref: None)
    frame = SimpleNamespace(metadata={"sweep_diagnostics": {}})
    fruits = [
        dict(centre=np.array([0.1 * i, 0, 0.2]), front=0.17, diameter=0.04,
             depth_support_fraction=1.0 - 0.1 * i)
        for i in range(len(paths))
    ]
    options = [(fruit, dict(detection_index=i, centre_world=[0, 0, 0.3]))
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


@pytest.mark.parametrize("blocked", [20, None])
def test_choose_reachable_view_with_more_visible_space(monkeypatch, blocked):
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
    monkeypatch.setattr(context, "view_openings",
                        lambda tree, camera, centre, radius: (0.02 if camera[0, 3] < 0 else 0, 0))
    result = context.choose_view(
        frame, [0, 0, 0], 0, 0, [0, 0.2, 0], None, [20.0, -20.0], [180] * 3, None,
    )
    assert result["angle_deg"] == -20
    diagnostic = frame.metadata["sweep_diagnostics"]["view_selection"]
    assert diagnostic["selected_angle_deg"] == -20
    if blocked is not None:
        assert diagnostic["evaluated"][0]["rejected"].endswith("joint_limit")


def test_metric_sphere_fit(geometry):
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
    result = fit_fruit(
        SimpleNamespace(depth=depth, intr=camera), dict(mask=mask), geometry.cfg
    )
    assert np.linalg.norm(result["centre"] - centre) < 0.002
    assert abs(result["diameter"] - 2 * radius) < 0.002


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
