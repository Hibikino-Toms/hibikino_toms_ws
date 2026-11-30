"""Specific regressions for geometry, observation validity and shared bus limits."""

from pathlib import Path
from types import SimpleNamespace
import math
import numpy as np
import pytest
import yaml
from vision_pkg.grab.geometry import FingerGeometry, fit_fruit
from vision_pkg.grab.planner import tool_rotation
from ee_grab_pkg.transport import SharedDxlServer

ROOT = Path(__file__).resolve().parents[3]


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


def test_rotation_orthogonal():
    r = tool_rotation(0.7, 100)
    assert np.allclose(r.T @ r, np.eye(3)) and np.linalg.det(r) > 0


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
                    degrees=[180, 192, 168],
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
