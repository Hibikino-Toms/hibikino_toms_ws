"""Standalone ROS interface for straight crawler patrol."""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger

from .straight_patrol import (
    DEFAULT_DISTANCE_M, DEFAULT_MIN_FORWARD_COMMAND_M_S, DEFAULT_MIN_REVERSE_COMMAND_M_S,
    DEFAULT_SPEED_M_S, DEFAULT_START_DIRECTION, StraightPatrol,
)


class StraightPatrolNode(Node):
    def __init__(self):
        super().__init__("straight_patrol")
        distance = self.declare_parameter("straight_distance_m", DEFAULT_DISTANCE_M).value
        speed = self.declare_parameter("straight_speed_m_s", DEFAULT_SPEED_M_S).value
        direction = self.declare_parameter("straight_start_direction", DEFAULT_START_DIRECTION).value
        forward_min = self.declare_parameter("min_forward_command_m_s", DEFAULT_MIN_FORWARD_COMMAND_M_S).value
        reverse_min = self.declare_parameter("min_reverse_command_m_s", DEFAULT_MIN_REVERSE_COMMAND_M_S).value
        self.motion = StraightPatrol(distance, speed, start_direction=direction,
                                     min_forward_command_m_s=forward_min,
                                     min_reverse_command_m_s=reverse_min)
        self.running = False
        self.odom_stamp = None
        self.drive = self.create_publisher(Twist, "/cmd_vel_cr", 1)
        self.create_subscription(Odometry, "/odom", self.odometry, qos_profile_sensor_data)
        self.create_subscription(Imu, "/livox/imu", self.imu, qos_profile_sensor_data)
        self.create_service(Trigger, "~/start", self.start)
        self.create_service(Trigger, "~/stop", self.stop)
        self.create_service(Trigger, "~/clear_fault", self.clear_fault)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(
            f"One-way distance {distance:g} m, speed command {speed:g} m/s, "
            f"minimum commands forward {forward_min:g}, reverse {reverse_min:g} m/s; "
            f"first leg {'forward' if self.motion.forward else 'reverse'}; "
            "waiting for /straight_patrol/start")

    def odometry(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pose = msg.pose.pose
        q = pose.orientation
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        if (not self.valid_stamp(stamp) or self.odom_stamp is not None and stamp <= self.odom_stamp
                or not all(math.isfinite(x) for x in (
                    pose.position.x, pose.position.y, q.x, q.y, q.z, q.w,
                    v.x, v.y, v.z, w.x, w.y, w.z))
                or abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1) > 0.01):
            return
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        stopped = math.hypot(v.x, v.y, v.z) <= 0.005 and max(abs(w.x), abs(w.y), abs(w.z)) <= 0.01
        self.odom_stamp = stamp
        self.motion.observe_odom((pose.position.x, pose.position.y, yaw), stopped, time.monotonic())

    def valid_stamp(self, stamp):
        return (stamp is not None
                and -0.05 <= self.get_clock().now().nanoseconds * 1e-9 - stamp < self.motion.odom_timeout)

    def imu(self, msg):
        self.motion.observe_imu(msg, time.monotonic())

    def drive_conflict(self):
        return (len(self.get_publishers_info_by_topic("/cmd_vel_cr")) > 1
                or len(self.get_publishers_info_by_topic("/crawler_pwms")) > 1
                or len(self.get_publishers_info_by_topic("/odom")) > 1)

    def start(self, _request, response):
        if self.motion.fault_reason:
            response.message = f"{self.motion.fault_reason}; clear the fault and start again"
        elif self.drive_conflict():
            response.message = "Competing crawler nodes detected"
        elif not self.valid_stamp(self.odom_stamp) or not self.motion.stopped(time.monotonic()):
            response.message = "Waiting for fresh, stopped wheel odometry"
        else:
            self.running = response.success = True
            response.message = "Straight patrol started"
        return response

    def stop(self, _request, response):
        self.running = False
        self.motion.pause()
        self.drive.publish(Twist())
        response.success = True
        response.message = "Stop requested"
        return response

    def clear_fault(self, _request, response):
        response.success = (not self.running and self.valid_stamp(self.odom_stamp)
                            and self.motion.stopped(time.monotonic()) and not self.drive_conflict())
        if response.success:
            self.motion.clear_fault()
        response.message = ("Cleared; explicit start required" if response.success
                            else "Requires fresh, stopped wheel odometry and exclusive crawler control")
        return response

    def tick(self):
        if not self.running:
            return
        if self.drive_conflict():
            self.motion.fault_reason = "straight_competing_crawler_nodes"
        elif not self.valid_stamp(self.odom_stamp):
            self.motion.fault_reason = "straight_odom_stale"
        was_forward = self.motion.forward
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = self.motion.command(time.monotonic(), self.running)
        self.drive.publish(cmd)
        direction = "forward" if self.motion.forward else "reverse"
        if self.motion.forward != was_forward:
            self.get_logger().info(f"Base stopped at {self.motion.position:.3f} m; next leg {direction}")
        if self.motion.fault_reason:
            self.running = False
            self.get_logger().error(
                f"{self.motion.fault_reason} during {direction} at {self.motion.position:.3f} m "
                f"(outward target {self.motion.distance:g} m); stopped, explicit restart required")


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = StraightPatrolNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.drive.publish(Twist())
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
