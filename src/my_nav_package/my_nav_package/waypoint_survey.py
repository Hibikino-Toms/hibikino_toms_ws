"""Expose the crawler pose in map coordinates for waypoint collection."""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


class WaypointSurvey(Node):
    def __init__(self):
        super().__init__('waypoint_survey')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pose_pub = self.create_publisher(PoseStamped, '~/pose', 10)
        self.create_timer(0.1, self.publish_pose)
        self.create_service(Trigger, '~/capture', self.capture)

    def map_pose(self):
        transform = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        age = self.get_clock().now() - Time.from_msg(transform.header.stamp)
        if age.nanoseconds > 1_000_000_000:
            raise TransformException('The map pose is older than one second.')
        pose = PoseStamped()
        pose.header = transform.header
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = transform.transform.rotation
        return pose

    def publish_pose(self):
        try:
            self.pose_pub.publish(self.map_pose())
        except TransformException:
            pass

    def capture(self, _request, response):
        try:
            pose = self.map_pose().pose
        except TransformException as exc:
            response.message = f'No recent map pose. Set the initial pose in RViz and check localization. {exc}'
            return response

        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        response.success = True
        response.message = (
            f'- x: {pose.position.x:.3f}\n'
            f'  y: {pose.position.y:.3f}\n'
            f'  yaw: {yaw:.3f}'
        )
        self.get_logger().info(f'Waypoint in map (meters, radians):\n{response.message}')
        return response


def main(args=None):
    rclpy.init(args=args)
    node = WaypointSurvey()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
