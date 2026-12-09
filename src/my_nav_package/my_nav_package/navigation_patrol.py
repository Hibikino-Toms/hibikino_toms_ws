"""Send one NavigateToPose goal at a time and repeat the waypoint list."""

import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger


class NavigationPatrol(Node):
    def __init__(self):
        super().__init__('navigation_patrol')
        route = self.declare_parameter('waypoints', Parameter.Type.DOUBLE_ARRAY).value
        if len(route) < 6 or len(route) % 3 or not all(math.isfinite(value) for value in route):
            raise ValueError('At least two waypoints with finite x, y, and yaw are required')
        self.waypoints = [tuple(route[i:i + 3]) for i in range(0, len(route), 3)]
        self.frame_id = self.declare_parameter('frame_id', 'map').value
        action_name = self.declare_parameter('action_name', '/navigate_to_pose').value
        self.client = ActionClient(self, NavigateToPose, action_name)
        self.index = 0
        self.running = False
        self.request = None
        self.goal = None
        self.create_service(Trigger, '~/start', self.start)
        self.create_service(Trigger, '~/stop', self.stop)
        self.create_timer(0.2, self.tick)
        self.get_logger().info(
            f'{len(self.waypoints)} waypoints loaded; waiting for /navigation_patrol/start')

    def start(self, _request, response):
        if self.running or self.request is not None or self.goal is not None:
            response.message = 'Patrol is running or waiting for the previous goal to finish'
        elif not self.client.server_is_ready():
            response.message = 'Nav2 is unavailable; set the initial pose and wait for Nav2'
        else:
            self.running = response.success = True
            response.message = f'Starting at waypoint {self.index + 1}'
        return response

    def stop(self, _request, response):
        self.stop_patrol()
        response.success = True
        response.message = 'Stop requested'
        return response

    def stop_patrol(self):
        if self.running:
            self.running = False
            if self.goal is not None:
                self.cancel_goal()

    def tick(self):
        if not self.running or self.request is not None or self.goal is not None:
            return
        if not self.client.server_is_ready():
            self.fail('Nav2 is unavailable')
            return
        x, y, yaw = self.waypoints[self.index]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        self.get_logger().info(f'Sending waypoint {self.index + 1}: x={x:g}, y={y:g}, yaw={yaw:g}')
        try:
            self.request = self.client.send_goal_async(goal, feedback_callback=self.goal_feedback)
        except Exception as error:
            self.fail(f'Goal send failed: {error}')
        else:
            self.request.add_done_callback(self.goal_response)

    def goal_response(self, future):
        self.request = None
        try:
            handle = future.result()
            if not handle.accepted:
                self.fail('Nav2 rejected the waypoint')
                return
            self.goal = handle
            handle.get_result_async().add_done_callback(self.goal_result)
            if not self.running:
                self.cancel_goal()
        except Exception as error:
            self.fail(f'Goal response failed: {error}')

    def goal_feedback(self, message):
        if not self.running or self.goal is None or message.goal_id != self.goal.goal_id:
            return
        current = message.feedback.current_pose
        if current.header.frame_id != self.frame_id:
            return
        x, y, yaw = self.waypoints[self.index]
        position = current.pose.position
        distance = math.hypot(x - position.x, y - position.y)
        if distance > 0.5:
            return
        q = current.pose.orientation
        actual_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y ** 2 + q.z ** 2))
        yaw_error = math.degrees(math.remainder(yaw - actual_yaw, math.tau))
        self.get_logger().info(
            f'Waypoint {self.index + 1}: {distance:.3f} m to goal, yaw error {yaw_error:+.1f} deg',
            throttle_duration_sec=2.0,
        )

    def goal_result(self, future):
        try:
            status = future.result().status
        except Exception as error:
            self.fail(f'Goal result failed: {error}')
            return
        self.goal = None
        if not self.running:
            self.get_logger().info(f'Patrol is stopped; Nav2 goal ended with status {status}')
        elif status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'Arrived at waypoint {self.index + 1}')
            self.index = (self.index + 1) % len(self.waypoints)
        else:
            self.fail(f'Waypoint {self.index + 1} ended with status {status}')

    def cancel_goal(self):
        try:
            self.goal.cancel_goal_async().add_done_callback(self.cancel_response)
        except Exception as error:
            self.get_logger().error(f'Could not request cancellation: {error}')

    def cancel_response(self, future):
        try:
            if not future.result().goals_canceling and self.goal is not None:
                self.get_logger().warning('Nav2 did not accept cancellation; waiting for goal result')
        except Exception as error:
            self.get_logger().error(f'Cancellation response failed: {error}')

    def fail(self, reason):
        self.stop_patrol()
        self.get_logger().error(f'{reason}; explicit restart required')


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = NavigationPatrol()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop_patrol()
            deadline = time.monotonic() + 1.0
            while (node.request is not None or node.goal is not None) and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            node.destroy_node()
        rclpy.shutdown()
