"""Display current grab state without delaying the motion controller."""

import json
import time
from collections import OrderedDict
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformException, TransformListener
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
from vision_pkg.hook.cut_intrinsics import from_packet
from .geometry import FingerGeometry
from .settings import load


class GrabPreview(Node):
    def __init__(self):
        super().__init__("grab_preview")
        self.declare_parameter("show_window", False)
        self.declare_parameter("fixed_frame", "tracking_base")
        default = Path(get_package_share_directory("vision_pkg")) / "config/grab_harvest.yaml"
        self.declare_parameter("config_file", str(default))
        cfg, mesh = load(self.get_parameter("config_file").value)
        self.geometry = FingerGeometry(cfg, mesh)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.info = OrderedDict()
        self.bridge = CvBridge()
        self.frames = OrderedDict()
        self.state = {}
        self.state_received_at = 0.0
        self.latest = None
        self.displayed = None
        self.output = self.create_publisher(Image, "/grab/overlay", 1)
        self.tool_points_pub = self.create_publisher(String, "/grab/tool_points", 1)
        self.keys = self.create_publisher(String, "/patrol/key", 1)
        self.create_subscription(Image, "/harvest_hook/input/rgb", self.receive, 1)
        self.create_subscription(String, "/harvest_hook/input/detections", self.detections, 1)
        self.create_subscription(CameraInfo, "/harvest_hook/input/camera_info", self.camera_info, 1)
        self.create_subscription(String, "/grab/state", self.status, 1)
        self.create_timer(0.10, self.tick)

    def receive(self, msg):
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        self.frames[key] = msg
        while len(self.frames) > 4:
            self.frames.popitem(last=False)

    def camera_info(self, msg):
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        self.info[key] = msg
        while len(self.info) > 4:
            self.info.popitem(last=False)

    def detections(self, msg):
        try:
            packet = json.loads(msg.data)
            self.latest = ((packet["sec"], packet["nanosec"]), packet)
        except (ValueError, KeyError, TypeError):
            return

    def status(self, msg):
        try:
            self.state = json.loads(msg.data)
            self.state_received_at = time.monotonic()
        except ValueError:
            return

    def draw_tool(self, image, info, packet, plan):
        if info is None:
            return []
        try:
            transform = self.tf.lookup_transform(
                self.get_parameter("fixed_frame").value, info.header.frame_id,
                Time.from_msg(info.header.stamp)
            ).transform
        except TransformException:
            return []
        t, q = transform.translation, transform.rotation
        view_rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        tool = np.asarray(plan["waypoints"][-1]["tool"])
        points = self.geometry.points(plan["degrees"])[::12]
        world = points @ tool[:3, :3].T + tool[:3, 3]
        optical = (world - [t.x, t.y, t.z]) @ view_rotation
        intr = from_packet(info, packet)
        pixels = []
        for point in optical[optical[:, 2] > 0.02]:
            pixel = intr.project(point)
            if not np.isfinite(pixel).all():
                continue
            u, v = np.rint(pixel).astype(int)
            if 0 <= u < image.shape[1] and 0 <= v < image.shape[0]:
                cv2.circle(image, (u, v), 1, (255, 0, 255), -1)
                pixels.append([int(u), int(v)])
        return pixels

    def tick(self):
        if self.latest is None:
            return
        key, packet = self.latest
        raw = self.frames.get(key)
        phase = self.state.get("phase", "WAIT_HANDOVER")
        reason = self.state.get("reason", "")
        token = (key, phase, reason)
        if raw is not None and token != self.displayed:
            image = self.bridge.imgmsg_to_cv2(raw, "bgr8").copy()
            cv2.putText(image, f"{phase} {reason[:82]}", (8, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 255), 1)
            plan = self.state.get("plan")
            points = []
            active_state = (
                time.monotonic() - self.state_received_at <= 0.6
                and phase not in ("WAIT_HANDOVER", "DONE", "EXHAUSTED", "TRUSS_SKIPPED",
                                  "STOPPED", "FAULT")
            )
            if plan and active_state:
                gap = self.state.get("finger_opening_m")
                label = f'fruit {1000*plan["diameter_m"]:.1f} mm'
                if gap is not None:
                    label += f"  CAD opening {1000*gap:.1f} mm"
                cv2.putText(image, label, (8, 45), cv2.FONT_HERSHEY_SIMPLEX,
                            0.45, (0, 255, 0), 1)
                points = self.draw_tool(image, self.info.get(key), packet, plan)
            for index, det in enumerate(packet["detections"]):
                if str(det.get("class_name", "")).lower() != "tomato":
                    continue
                x0, y0, x1, y1 = map(int, det["box"])
                colour = (0, 220, 0) if index == self.state.get("detection_index") else (0, 220, 255)
                cv2.rectangle(image, (x0, y0), (x1, y1), colour, 1)
                ripe = (det.get("ripeness") or {}).get("is_ripe")
                label = "RIPE" if ripe is True else "UNRIPE" if ripe is False else "UNKNOWN"
                cv2.putText(image, f"tomato {index} {label}", (x0, max(60, y0 - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.34, colour, 1)
            overlay = self.bridge.cv2_to_imgmsg(image, "bgr8")
            overlay.header = raw.header
            self.output.publish(overlay)
            stamp = key[0] + key[1] * 1e-9
            self.tool_points_pub.publish(String(data=json.dumps(
                {"stamp": stamp, "points": points}, separators=(",", ":")
            )))
            if self.get_parameter("show_window").value:
                cv2.imshow("Grab harvest", image)
            self.displayed = token
        if self.get_parameter("show_window").value and cv2.waitKey(1) == 32:
            self.keys.publish(String(data=" "))


def main(args=None):
    rclpy.init(args=args)
    node = GrabPreview()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()
