"""Torque-off joint monitor for hand-positioning and measuring the arm."""

from __future__ import annotations

import json
import math
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from .modules.can_mixed_backend import (
    CanMixedMotorBackend,
    _DynamixelQ3,
    _RmdSerialBridge,
)
from .modules.ik_solver_arm3 import InverseKinematicsSolver


def load_config(path):
    import yaml

    with open(path, encoding="utf-8") as stream:
        value = yaml.safe_load(stream)
    if not isinstance(value, dict):
        raise ValueError("arm config must contain a YAML mapping")
    return value


class ArmJointMonitor(Node):
    """Read RMD/Dynamixel angles without arming or commanding joint motion."""

    DXL_IDS = (2, 3, 4, 5)
    DXL_NAMES = {2: "roll", 3: "right_finger", 4: "left_finger", 5: "q3"}

    def __init__(self):
        super().__init__("arm_joint_monitor")
        self.declare_parameter("config_file", "")
        self.declare_parameter("rate_hz", 2.0)
        rate = float(self.get_parameter("rate_hz").value)
        if not math.isfinite(rate) or not 0.2 <= rate <= 10.0:
            raise ValueError("rate_hz must be finite and within 0.2..10")
        config_path = str(self.get_parameter("config_file").value)
        if not config_path:
            config_path = (
                get_package_share_directory("arm_controller_pkg")
                + "/config/xy_robot_config.yaml"
            )
        self.config = load_config(config_path)
        self.can_config = self.config["can_mixed_backend"]
        self.dxl_params = self.config["dxl_params"]
        self.dxl = None
        self.bridge = None
        self.calibration = {
            name: CanMixedMotorBackend._calibration_axis(self.can_config, name)
            for name in ("q1", "q2")
        }
        self.calibration_valid = bool(self.can_config.get("calibration_valid", False))
        self.solver = None
        if self.calibration_valid and all(self.calibration.values()):
            ik_config = dict(
                self.config["ik_solver_params"],
                joint_limits_deg=self.config["joint_limits_deg"],
            )
            self.solver = InverseKinematicsSolver(ik_config)

        try:
            self._open_and_release_dxl()
            self._open_disarmed_rmd_bridge()
        except Exception:
            self._close_hardware()
            raise

        self.state_pub = self.create_publisher(String, "/arm/joint_monitor", 10)
        self._last_log = 0.0
        self.timer = self.create_timer(1.0 / rate, self.sample)
        self.get_logger().warning(
            "Torque-off measurement mode: DXL IDs 2-5 torque verified OFF; "
            "RMD bridge verified disarmed. No position goals or torque enable are sent."
        )
        self.get_logger().info(f"Using arm config: {config_path}")

    def _open_and_release_dxl(self):
        q3_config = self.can_config.get("q3", {})
        self.dxl = _DynamixelQ3(
            self.dxl_params,
            angle_trim_deg=q3_config.get("angle_trim_deg", 0.0),
            direction=q3_config.get("direction", 1),
        )
        torque_address = int(self.dxl_params["ADDR_TORQUE_ENABLE"])
        present_address = int(self.dxl_params["ADDR_PRESENT_POSITION"])
        low = int(self.dxl_params["DXL_MIN_POSITION_VALUE"])
        high = int(self.dxl_params["DXL_MAX_POSITION_VALUE"])
        failures = []
        for motor_id in self.DXL_IDS:
            self.dxl.motor_id = motor_id
            try:
                # Explicitly release the arm/gripper servos for hand movement.
                self.dxl._write(torque_address, 0, 1)
                torque = self.dxl._read(torque_address, 1)
                tick = self.dxl._read(present_address, 4)
                if torque != 0:
                    failures.append(f"ID{motor_id} torque readback={torque}")
                if not low <= tick <= high:
                    failures.append(f"ID{motor_id} present tick={tick} outside {low}..{high}")
            except Exception as exc:  # Keep trying to release the other IDs.
                failures.append(f"ID{motor_id}: {type(exc).__name__}: {exc}")
        if failures:
            raise RuntimeError("could not verify all DXL torques OFF: " + "; ".join(failures))
        self.dxl.motor_id = int(self.dxl_params.get("q3_motor_id", 5))

    def _open_disarmed_rmd_bridge(self):
        self.bridge = _RmdSerialBridge(
            str(self.can_config["arduino_serial_number"]),
            int(self.can_config.get("baudrate", 115200)),
            float(self.can_config.get("communication_timeout_sec", 0.8)),
        )
        state = self.bridge.read()
        if state["armed"] != 0:
            self.bridge.stop()
            time.sleep(0.05)
            state = self.bridge.read()
        if state["armed"] != 0:
            raise RuntimeError("RMD bridge did not confirm disarmed state")
        self.last_rmd = state

    def _joint_angle(self, raw_cdeg, axis):
        calibration = self.calibration[axis]
        if calibration is None:
            return None
        return math.radians(
            (raw_cdeg - calibration["zero_cdeg"])
            / (100.0 * calibration["direction"])
        )

    def sample(self):
        try:
            rmd = self.bridge.read()
            if rmd["armed"] != 0:
                self.bridge.stop()
                raise RuntimeError("RMD bridge armed unexpectedly; STOP sent")
            self.last_rmd = rmd
            raw_cdeg = [rmd["x8_position_cdeg"], rmd["x6_position_cdeg"]]
            q1 = self._joint_angle(raw_cdeg[0], "q1")
            q2 = self._joint_angle(raw_cdeg[1], "q2")

            dxl_rows = {}
            q3 = None
            p = self.dxl_params
            for motor_id in self.DXL_IDS:
                self.dxl.motor_id = motor_id
                torque = self.dxl._read(int(p["ADDR_TORQUE_ENABLE"]), 1)
                tick = self.dxl._read(int(p["ADDR_PRESENT_POSITION"]), 4)
                if torque != 0:
                    self.dxl._write(int(p["ADDR_TORQUE_ENABLE"]), 0, 1)
                    torque = self.dxl._read(int(p["ADDR_TORQUE_ENABLE"]), 1)
                    if torque != 0:
                        raise RuntimeError(f"DXL ID{motor_id} torque is not OFF")
                motor_deg = (
                    (tick - int(p["DXL_MIN_POSITION_VALUE"]))
                    / (int(p["DXL_MAX_POSITION_VALUE"]) - int(p["DXL_MIN_POSITION_VALUE"]))
                    * float(p["MAX_ANGLE"])
                )
                dxl_rows[str(motor_id)] = dict(
                    name=self.DXL_NAMES[motor_id], tick=tick,
                    motor_angle_deg=round(motor_deg, 3), torque=torque,
                )
                if motor_id == int(p.get("q3_motor_id", 5)):
                    q3 = self.dxl.joint_from_tick(tick)

            joints = None if None in (q1, q2, q3) else [q1, q2, q3]
            pose = None if joints is None or self.solver is None else self.solver.forward_kinematics(joints)
            payload = dict(
                stamp=self.get_clock().now().nanoseconds / 1e9,
                mode="torque_off_read_only",
                rmd=dict(
                    x8_id0_raw_deg=round(rmd["x8_position_cdeg"] / 100.0, 3),
                    x6_id1_raw_deg=round(rmd["x6_position_cdeg"] / 100.0, 3),
                    x8_speed_deg_s=rmd["x8_speed_dps"],
                    x6_speed_deg_s=rmd["x6_speed_dps"],
                    armed=rmd["armed"],
                ),
                dynamixel=dxl_rows,
                calibrated_joints_deg=None if joints is None or not self.calibration_valid else [
                    round(math.degrees(value), 3) for value in joints
                ],
                overall_arm_yaw_deg=None if pose is None else round(math.degrees(float(pose[2])), 3),
                planar_fk_endpoint_m=None if pose is None else [
                    round(float(pose[0]), 5), round(float(pose[1]), 5)
                ],
                z_position_m=None,
                z_note="Z is not opened by this read-only joint monitor",
            )
            self.state_pub.publish(String(data=json.dumps(payload, allow_nan=False)))
            now = time.monotonic()
            if now - self._last_log >= 1.0:
                self._last_log = now
                dxl_summary = ", ".join(
                    f"ID{motor_id} {self.DXL_NAMES[motor_id]}="
                    f"{dxl_rows[str(motor_id)]['motor_angle_deg']:.1f}deg"
                    for motor_id in self.DXL_IDS
                )
                joint_summary = "uncalibrated" if joints is None or pose is None else (
                    "q1/q2/q3=" + "/".join(f"{math.degrees(v):+.2f}" for v in joints)
                    + f"deg yaw={math.degrees(float(pose[2])):+.2f}deg"
                    + f" FKxy=({pose[0]*1000:.1f},{pose[1]*1000:.1f})mm"
                )
                self.get_logger().info(
                    f"RMD raw X8/X6={rmd['x8_position_cdeg']/100:+.2f}/"
                    f"{rmd['x6_position_cdeg']/100:+.2f}deg; {joint_summary}; {dxl_summary}; "
                    "DXL torque=OFF"
                )
        except Exception as exc:
            self.get_logger().error(f"joint measurement failed: {type(exc).__name__}: {exc}")

    def _close_hardware(self):
        if self.bridge is not None:
            self.bridge.close()
            self.bridge = None
        if self.dxl is not None:
            self.dxl.close()
            self.dxl = None

    def destroy_node(self):
        self._close_hardware()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArmJointMonitor()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
