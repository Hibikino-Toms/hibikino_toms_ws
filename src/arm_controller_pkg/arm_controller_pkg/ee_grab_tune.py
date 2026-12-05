"""Keyboard commissioning tool for adjusting two-finger grasp current."""

from __future__ import annotations

import math
import os
import select
import sys
import termios
import time
import tty
import uuid
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from ee_grab_pkg.finger_tip import FingerTipKinematics
from ee_grab_pkg.transport import SharedDxlServer, request
from .modules.can_mixed_backend import _DynamixelQ3


class EEGrabTuner(Node):
    """Open/close the fingers in small steps and tune their current cap."""

    def __init__(self):
        super().__init__("ee_grab_tune")
        self.declare_parameter("config_file", "")
        self.declare_parameter("ee_config_file", "")
        self.declare_parameter("angle_step_deg", 2.0)
        self.declare_parameter("current_step_ma", 10.0)
        self.declare_parameter("current_start_ma", 100.0)
        self.declare_parameter("current_min_ma", 30.0)
        self.declare_parameter("speed_deg_s", 6.0)
        self.declare_parameter("angle_margin_deg", 1.0)

        self.fd = sys.stdin.fileno()
        if not sys.stdin.isatty():
            raise RuntimeError("ee_grab_tune needs an interactive terminal")
        self.termios_saved = termios.tcgetattr(self.fd)
        self.terminal_changed = False
        self.q3 = None
        self.server = None
        self.socket_path = ""
        self.owner = uuid.uuid4().hex
        self.target = None
        self.current_cap_ma = 0.0
        self.last_status = 0.0
        self.closed = False

        try:
            self._load_configuration()
            tty.setcbreak(self.fd)
            self.terminal_changed = True
            self._start_bus_and_hold()
        except Exception:
            self._close_hardware()
            self._restore_terminal()
            raise

        self.timer = self.create_timer(0.1, self._tick)
        self.get_logger().warning(
            "Manual EE tuning only: ID3/ID4 move in 2-degree steps; "
            "no fruit/harvest logic is active. Keep the fingers clear of hands and obstacles."
        )
        self.get_logger().info(
            "Keys: o=open 2deg, c=close 2deg, -=current -step, "
            "==current +step, i=status, Space/q=hold and quit"
        )

    @staticmethod
    def _yaml(path):
        value = yaml.safe_load(Path(path).expanduser().read_text(encoding="utf-8"))
        if not isinstance(value, dict):
            raise ValueError(f"configuration must be a YAML mapping: {path}")
        return value

    def _load_configuration(self):
        config_path = str(self.get_parameter("config_file").value)
        if not config_path:
            try:
                config_path = (
                    Path(get_package_share_directory("vision_pkg"))
                    / "config/vision_grab_harvest.yaml"
                )
            except LookupError:
                # Keep the standalone split-config setup usable in minimal
                # arm-only workspaces; the full workspace defaults to unified.
                config_path = (
                    Path(get_package_share_directory("arm_controller_pkg"))
                    / "config/xy_robot_config.yaml"
                )
        root = self._yaml(config_path)

        if root.get("config_schema") == "vision_grab_harvest/v1":
            tracking = root["tracking"]
            ee = root["ee"]
            harvest = root.get("harvest", {})
            limits = root.get("software_limits", {}).get("dynamixel_limits_deg", {})
        else:
            tracking = root
            ee_path = str(self.get_parameter("ee_config_file").value)
            if not ee_path:
                ee_path = (
                    Path(get_package_share_directory("ee_grab_pkg"))
                    / "config/grab.yaml"
                )
            ee = self._yaml(ee_path)
            harvest = {}
            limits = {}

        self.q3_config = tracking.get("can_mixed_backend", {}).get("q3", {})
        self.dx_params = dict(tracking["dxl_params"])
        if root.get("config_schema") == "vision_grab_harvest/v1":
            joint_limits = root.get("software_limits", {}).get("joint_limits_deg", {})
            if "q3" not in joint_limits:
                raise ValueError("unified YAML is missing software_limits.joint_limits_deg.q3")
            q3_direction = float(self.q3_config.get("direction", 1.0))
            q3_trim = float(self.q3_config.get("angle_trim_deg", 0.0))
            q3_min = float(joint_limits["q3"]["min_deg"])
            q3_max = float(joint_limits["q3"]["max_deg"])
            if (q3_direction not in (-1.0, 1.0)
                    or not all(math.isfinite(v) for v in (q3_trim, q3_min, q3_max))
                    or q3_min >= q3_max):
                raise ValueError("invalid unified Q3 calibration/limits")
            motor_bounds = sorted(
                180.0 + (angle - q3_trim) / q3_direction
                for angle in (q3_min, q3_max)
            )
            self.dx_params["DXL_5_MIN_DEG"], self.dx_params["DXL_5_MAX_DEG"] = motor_bounds
        self.ee = ee
        self.ee.setdefault("roll_limits_deg", [90.0, 270.0])
        self.ee.setdefault("right_limits_deg", [90.0, 190.0])
        self.ee.setdefault("left_limits_deg", [170.0, 270.0])
        dimensions = {**self.ee, **harvest}
        self.tip_kinematics = FingerTipKinematics(
            float(dimensions.get("finger_length_m", 0.070)),
            float(dimensions.get("finger_tip_lateral_offset_m", 0.0)),
            float(dimensions.get("finger_tip_gap_straight_m", 0.028)),
        )
        if len(self.ee["right_limits_deg"]) != 2 or len(self.ee["left_limits_deg"]) != 2:
            raise ValueError("finger angle limits need [min, max]")

        ranges = {
            2: limits.get("id2", {}).get("min_deg", self.ee["roll_limits_deg"][0]),
            3: limits.get("id3", {}).get("min_deg", self.ee["right_limits_deg"][0]),
            4: limits.get("id4", {}).get("min_deg", self.ee["left_limits_deg"][0]),
        }
        highs = {
            2: limits.get("id2", {}).get("max_deg", self.ee["roll_limits_deg"][1]),
            3: limits.get("id3", {}).get("max_deg", self.ee["right_limits_deg"][1]),
            4: limits.get("id4", {}).get("max_deg", self.ee["left_limits_deg"][1]),
        }
        for ident in (2, 3, 4):
            lo, hi = float(ranges[ident]), float(highs[ident])
            if not math.isfinite(lo) or not math.isfinite(hi) or lo >= hi:
                raise ValueError(f"invalid ID{ident} angle limits")
            self.dx_params[f"DXL_{ident}_MIN_DEG"] = lo
            self.dx_params[f"DXL_{ident}_MAX_DEG"] = hi
        self.limits = {
            ident: (self.dx_params[f"DXL_{ident}_MIN_DEG"],
                    self.dx_params[f"DXL_{ident}_MAX_DEG"])
            for ident in (2, 3, 4)
        }

        self.angle_step = float(self.get_parameter("angle_step_deg").value)
        self.current_step = float(self.get_parameter("current_step_ma").value)
        self.current_min = float(self.get_parameter("current_min_ma").value)
        self.current_max = min(float(self.ee["maximum_current_ma"]), 500.0)
        self.current_cap_ma = float(self.get_parameter("current_start_ma").value)
        self.speed = float(self.get_parameter("speed_deg_s").value)
        self.angle_margin = float(self.get_parameter("angle_margin_deg").value)
        for name, value in (
            ("angle_step_deg", self.angle_step),
            ("current_step_ma", self.current_step),
            ("current_min_ma", self.current_min),
            ("speed_deg_s", self.speed),
            ("angle_margin_deg", self.angle_margin),
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if not self.current_min <= self.current_cap_ma <= self.current_max:
            raise ValueError("current_start_ma must be within current_min_ma..maximum_current_ma")
        if self.current_min >= self.current_max or self.current_step > self.current_max:
            raise ValueError("invalid current adjustment range")
        if self.speed > 20 or self.angle_margin >= min(
            self.limits[3][1] - self.limits[3][0],
            self.limits[4][1] - self.limits[4][0],
        ) / 2:
            raise ValueError("unsafe speed or angle margin")

        self.socket_path = str(self.ee.get("socket") or f"/tmp/toms_ee_tune_{os.getpid()}.sock")
        if os.path.exists(self.socket_path):
            # Do not remove a path unless it is clearly stale; SharedDxlServer
            # performs the active-owner check and reports conflicts itself.
            self.get_logger().info(f"Checking existing EE socket: {self.socket_path}")

    def _start_bus_and_hold(self):
        self.q3 = _DynamixelQ3(
            self.dx_params,
            direction=self.q3_config.get("direction", 1),
            angle_trim_deg=self.q3_config.get("angle_trim_deg", 0.0),
        )
        self.server = SharedDxlServer(self.q3, self.socket_path)
        sample = request(self.socket_path, "sample")
        if sample.get("fault"):
            raise RuntimeError(sample["fault"])
        ids = [axis["id"] for axis in sample["axes"]]
        if ids != [2, 3, 4]:
            raise RuntimeError(f"unexpected EE Dynamixel IDs: {ids}")
        enabled = request(
            self.socket_path,
            "enable",
            owner=self.owner,
            current_cap_ma=self.current_cap_ma,
            speed_deg_s=self.speed,
        )
        self.target = [float(degree) for degree in enabled["degrees"]]
        applied = request(
            self.socket_path,
            "set_current",
            owner=self.owner,
            current_cap_ma=self.current_cap_ma,
        )
        self.current_cap_ma = float(applied["applied_current_ma"])
        self.get_logger().info(
            "EE held at measured startup angles; no initial finger motion. "
            f"angle limits ID3={self.limits[3]}, ID4={self.limits[4]} deg; "
            f"finger current cap={self.current_cap_ma:.1f} mA; "
            f"estimated tip opening={self._opening_mm(self.target):.1f} mm"
        )

    def _tick(self):
        if self.closed:
            return
        try:
            self._poll_key()
            if self.closed:
                return
            request(self.socket_path, "keepalive", owner=self.owner)
            now = time.monotonic()
            if now - self.last_status >= 1.0:
                self.last_status = now
                sample = request(self.socket_path, "sample")
                axes = {axis["id"]: axis for axis in sample["axes"]}
                self.get_logger().info(
                    f"ID3 right={axes[3]['degree']:.1f}deg/{axes[3]['current_ma']:+.0f}mA, "
                    f"ID4 left={axes[4]['degree']:.1f}deg/{axes[4]['current_ma']:+.0f}mA; "
                    f"goal={self.target[1]:.1f}/{self.target[2]:.1f}deg; "
                    f"tip opening measured/goal="
                    f"{self._opening_mm([axes[i]['degree'] for i in (2, 3, 4)]):.1f}/"
                    f"{self._opening_mm(self.target):.1f}mm; "
                    f"current cap={self.current_cap_ma:.0f}mA"
                )
        except Exception as exc:
            self.get_logger().error(f"EE tuning stopped: {type(exc).__name__}: {exc}")
            self._hold_and_shutdown()

    def _poll_key(self):
        ready, _, _ = select.select([self.fd], [], [], 0.0)
        if not ready:
            return
        key = os.read(self.fd, 1).decode(errors="ignore")
        if key in ("q", " ", "\x1b"):
            self._hold_and_shutdown()
        elif key == "i":
            self.last_status = 0.0
        elif key == "o":
            self._move_fingers(opening=True)
        elif key == "c":
            self._move_fingers(opening=False)
        elif key in ("-", "_"):
            self._adjust_current(-self.current_step)
        elif key in ("=", "+"):
            self._adjust_current(self.current_step)

    def _move_fingers(self, *, opening):
        # ID3 opens toward lower degrees; ID4 opens toward higher degrees.
        signs = (-1.0, 1.0) if opening else (1.0, -1.0)
        for index, ident, sign in ((1, 3, signs[0]), (2, 4, signs[1])):
            low, high = self.limits[ident]
            low += self.angle_margin
            high -= self.angle_margin
            self.target[index] = min(high, max(low, self.target[index] + sign * self.angle_step))
        request(
            self.socket_path,
            "move",
            owner=self.owner,
            degrees=self.target,
        )
        action = "open" if opening else "close"
        self.get_logger().info(
            f"{action} step accepted; ID3/ID4 goals="
            f"{self.target[1]:.1f}/{self.target[2]:.1f}deg; "
            f"estimated tip opening={self._opening_mm(self.target):.1f}mm"
        )

    def _opening_mm(self, degrees):
        """Estimate the inner tip-to-tip gap from calibrated finger geometry."""
        return self.tip_kinematics.gap(degrees[1], degrees[2]) * 1000.0

    def _adjust_current(self, delta):
        requested = min(
            self.current_max,
            max(self.current_min, self.current_cap_ma + delta),
        )
        if abs(requested - self.current_cap_ma) < 1e-6:
            self.get_logger().info(
                f"current cap already at {self.current_cap_ma:.1f} mA bound"
            )
            return
        result = request(
            self.socket_path,
            "set_current",
            owner=self.owner,
            current_cap_ma=requested,
        )
        self.current_cap_ma = float(result["applied_current_ma"])
        self.get_logger().info(
            f"finger current cap requested={requested:.1f}mA, "
            f"applied={self.current_cap_ma:.1f}mA "
            f"(ID3/ID4={result['finger_current_ma'][0]:.1f}/"
            f"{result['finger_current_ma'][1]:.1f}mA)"
        )

    def _hold_and_shutdown(self):
        if self.closed:
            return
        self.closed = True
        try:
            if self.server is not None:
                request(self.socket_path, "stop", owner=self.owner)
                self.get_logger().info("Measured EE positions held; torque remains enabled")
        except Exception as exc:
            self.get_logger().error(f"EE hold request failed: {exc}")

    def _close_hardware(self):
        server, self.server = self.server, None
        if server is not None:
            try:
                server.close()
            except Exception as exc:
                self.get_logger().error(f"EE bus server cleanup failed: {exc}")
        q3, self.q3 = self.q3, None
        if q3 is not None:
            try:
                q3.close()
            except Exception as exc:
                self.get_logger().error(f"U2D2 cleanup failed: {exc}")

    def _restore_terminal(self):
        if self.terminal_changed:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.termios_saved)
            self.terminal_changed = False

    def destroy_node(self):
        if not self.closed:
            self._hold_and_shutdown()
        try:
            self._close_hardware()
        finally:
            self._restore_terminal()
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = EEGrabTuner()
        while rclpy.ok() and not node.closed:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f"ee_grab_tune: {type(exc).__name__}: {exc}", file=sys.stderr)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
