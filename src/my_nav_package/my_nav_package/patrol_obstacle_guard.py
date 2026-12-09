"""Filter crawler velocity commands using the front and rear Livox sectors."""

import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points


class PatrolObstacleGuard(Node):
    def __init__(self):
        super().__init__('patrol_obstacle_guard')
        self.declare_parameters('', [
            ('cmd_vel_in', '/cmd_vel'),
            ('cmd_vel_out', '/cmd_vel_guarded'),
            ('cloud_topic', '/livox/lidar'),
            ('cloud_frame', 'livox_frame'),
            ('half_angle_deg', 3.0),
            ('min_range_m', 0.50),
            ('max_range_m', 0.80),
            ('min_height_m', 0.0),
            ('max_height_m', 1.5),
            ('cloud_timeout_sec', 0.35),
            ('command_timeout_sec', 0.25),
            ('clear_hold_sec', 0.30),
        ])
        cmd_in = self.parameter('cmd_vel_in')
        cmd_out = self.parameter('cmd_vel_out')
        if self.resolve_topic_name(cmd_in) == self.resolve_topic_name(cmd_out):
            raise ValueError('cmd_vel_in and cmd_vel_out must be different topics')
        self.frame = self.parameter('cloud_frame')
        half_angle = self.parameter('half_angle_deg')
        self.min_range = self.parameter('min_range_m')
        self.max_range = self.parameter('max_range_m')
        self.min_height = self.parameter('min_height_m')
        self.max_height = self.parameter('max_height_m')
        self.cloud_timeout = self.parameter('cloud_timeout_sec')
        self.command_timeout = self.parameter('command_timeout_sec')
        self.clear_hold = self.parameter('clear_hold_sec')
        if not (0.0 < half_angle < 90.0
                and 0.0 < self.min_range < self.max_range < math.inf
                and math.isfinite(self.min_height) and math.isfinite(self.max_height)
                and self.min_height < self.max_height
                and 0.0 < self.cloud_timeout < math.inf
                and 0.0 < self.command_timeout < math.inf
                and 0.0 <= self.clear_hold < math.inf):
            raise ValueError('Invalid obstacle guard angles, ranges, heights or timeouts')
        self.sector_slope = math.tan(math.radians(half_angle))

        self.cloud_received_at = None
        self.cloud_stamp_ns = None
        self.front_distance = None
        self.rear_distance = None
        self.forward_blocked_until = -math.inf
        self.reverse_blocked_until = -math.inf
        self.command = None
        self.command_received_at = None
        self.stop_reason = None
        self.passing_motion = False
        self.lidar_ready = False
        self.reported_obstacles = set()

        self.cloud_topic = self.parameter('cloud_topic')
        self.output = self.create_publisher(Twist, cmd_out, 1)
        self.create_subscription(Twist, cmd_in, self.on_command, 1)
        self.create_subscription(
            PointCloud2, self.cloud_topic, self.on_cloud,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.create_timer(0.05, self.publish_command, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f'{cmd_in} -> {cmd_out}: forward/reverse LiDAR guard, '
            f'±{half_angle:g} degrees and {self.min_range:g}–{self.max_range:g} m')
        self.get_logger().info(f'LIDAR WAITING: {self.cloud_topic} [{self.frame}]')

    def parameter(self, name):
        return self.get_parameter(name).value

    def on_command(self, msg):
        self.command = msg
        self.command_received_at = time.monotonic()
        self.publish_command()

    def fresh_stamp(self, stamp_ns):
        age_sec = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
        return stamp_ns > 0 and -0.05 <= age_sec <= self.cloud_timeout

    def on_cloud(self, msg):
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if msg.header.frame_id != self.frame or not self.fresh_stamp(stamp_ns):
            return
        if self.cloud_stamp_ns is not None and stamp_ns <= self.cloud_stamp_ns:
            return
        try:
            points = read_points(msg, field_names=['x', 'y', 'z'])
            x, y, z = points['x'], points['y'], points['z']
        except (AssertionError, IndexError, KeyError, TypeError, ValueError):
            return
        finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        if not np.any(finite & ((x != 0) | (y != 0) | (z != 0))):
            return

        # livox_frame shares the crawler's forward axis and planar origin.
        # Check all allowed points within either angular sector.
        sector = finite & (z >= self.min_height) & (z <= self.max_height)
        sector &= np.abs(y) <= np.abs(x) * self.sector_slope
        sector_x = x[sector]
        distance = np.hypot(sector_x, y[sector])
        in_range = (distance >= self.min_range) & (distance <= self.max_range)
        now = time.monotonic()
        self.front_distance = self.nearest_distance(distance, in_range & (sector_x > 0.0))
        self.rear_distance = self.nearest_distance(distance, in_range & (sector_x < 0.0))
        if self.front_distance is not None:
            self.forward_blocked_until = now + self.clear_hold
        if self.rear_distance is not None:
            self.reverse_blocked_until = now + self.clear_hold
        self.cloud_received_at = now
        self.cloud_stamp_ns = stamp_ns
        self.publish_command()

    @staticmethod
    def nearest_distance(distance, mask):
        nearest = float(np.min(distance, where=mask, initial=np.inf))
        return nearest if math.isfinite(nearest) else None

    def cloud_is_fresh(self, now):
        return (self.cloud_received_at is not None
                and now - self.cloud_received_at < self.cloud_timeout
                and self.fresh_stamp(self.cloud_stamp_ns))

    def blocked_reason(self, now, cloud_fresh, front_blocked, rear_blocked):
        if self.command is None or now - self.command_received_at >= self.command_timeout:
            return 'waiting for a fresh command'
        command = self.command
        components = (command.linear.x, command.linear.y, command.linear.z,
                      command.angular.x, command.angular.y, command.angular.z)
        if not all(math.isfinite(value) for value in components):
            return 'invalid velocity command'
        if command.linear.x == 0.0 and command.angular.z == 0.0:
            return None
        if not cloud_fresh:
            return 'waiting for a fresh Livox cloud'
        if command.linear.x > 0.0 and front_blocked:
            return 'obstacle in the front sector'
        if command.linear.x < 0.0 and rear_blocked:
            return 'obstacle in the rear sector'
        return None

    def report_obstacle(self, sector, blocked, distance):
        if distance is not None and sector not in self.reported_obstacles:
            self.reported_obstacles.add(sector)
            self.get_logger().warning(f'OBSTACLE {sector}: detected at {distance:.3f} m')
        elif not blocked and sector in self.reported_obstacles:
            self.reported_obstacles.remove(sector)
            self.get_logger().info(f'OBSTACLE {sector}: clear')

    def publish_command(self):
        now = time.monotonic()
        cloud_fresh = self.cloud_is_fresh(now)
        front_blocked = self.front_distance is not None or now <= self.forward_blocked_until
        rear_blocked = self.rear_distance is not None or now <= self.reverse_blocked_until
        reason = self.blocked_reason(now, cloud_fresh, front_blocked, rear_blocked)
        self.output.publish(Twist() if reason else self.command)

        if cloud_fresh != self.lidar_ready:
            if cloud_fresh:
                self.get_logger().info(f'LIDAR READY: receiving {self.cloud_topic}')
            else:
                self.get_logger().warning(f'LIDAR STALE: no fresh cloud on {self.cloud_topic}')
            self.lidar_ready = cloud_fresh
        if cloud_fresh:
            self.report_obstacle('FRONT', front_blocked, self.front_distance)
            self.report_obstacle('REAR', rear_blocked, self.rear_distance)

        passing_motion = reason is None and (
            self.command.linear.x != 0.0 or self.command.angular.z != 0.0)
        if reason is not None and reason != self.stop_reason:
            if self.passing_motion or reason != 'waiting for a fresh command':
                self.get_logger().warning(f'CMD STOP: {reason}')
        elif passing_motion and not self.passing_motion:
            self.get_logger().info(
                f'CMD PASS: vx={self.command.linear.x:+.3f} m/s, '
                f'wz={self.command.angular.z:+.3f} rad/s')
        self.stop_reason = reason
        self.passing_motion = passing_motion


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = PatrolObstacleGuard()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.output.publish(Twist())
            node.destroy_node()
        rclpy.try_shutdown()
