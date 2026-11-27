"""Commissioning-only U2D2 owner. Does not activate or command arm ID5."""

import rclpy
from rclpy.node import Node
from pathlib import Path
import yaml
from ee_grab_pkg.transport import SharedDxlServer


def main(args=None):
    from arm_controller_pkg.modules.can_mixed_backend import _DynamixelQ3

    rclpy.init(args=args)
    node = Node("ee_grab_bus")
    node.declare_parameter("tracking_config", "")
    node.declare_parameter("socket", "/tmp/toms_grab_dxl.sock")
    robot = yaml.safe_load(
        Path(node.get_parameter("tracking_config").value).read_text()
    )
    q3 = _DynamixelQ3(robot["dxl_params"])
    server = SharedDxlServer(q3, node.get_parameter("socket").value)
    node.get_logger().info(
        "EE commissioning bus ready; ID5 activation is owned by the arm launch"
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if server.enabled:
                with q3.io_lock:
                    server.hold()
        finally:
            server.close()
            q3.close()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
