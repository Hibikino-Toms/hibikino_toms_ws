"""Test-only Nav2 action endpoint and measured-base simulation, no hardware."""
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose


class NavigationFixture(Node):
    def __init__(self):
        super().__init__('patrol_fake_navigation')
        self.goals=[]
        self.cancels=0
        self.drive=Twist()
        self.x=0.
        self.stop_event=threading.Event()
        self.group=ReentrantCallbackGroup()
        self.server=ActionServer(self,NavigateToPose,'/navigate_to_pose',
            execute_callback=self.execute,goal_callback=lambda request:GoalResponse.ACCEPT,
            cancel_callback=lambda request:CancelResponse.ACCEPT,callback_group=self.group)
        self.odom_pub=self.create_publisher(Odometry,'/odom',10)
        self.vel_pub=self.create_publisher(Twist,'/cmd_vel',1)
        self.create_subscription(Twist,'/cmd_vel_cr',self.receive,1,callback_group=self.group)
        self.create_timer(.05,self.tick,callback_group=self.group)

    def receive(self,msg):
        self.drive=msg

    def tick(self):
        self.x+=self.drive.linear.x*.05
        odom=Odometry()
        odom.header.stamp=self.get_clock().now().to_msg()
        odom.header.frame_id='odom'
        odom.child_frame_id='base_link'
        odom.pose.pose.position.x=self.x
        odom.pose.pose.orientation.w=1.
        odom.twist.twist=self.drive
        self.odom_pub.publish(odom)
        nav=Twist()
        nav.linear.x=.02
        self.vel_pub.publish(nav)

    def execute(self,handle):
        pose=handle.request.pose
        self.goals.append([pose.pose.position.x,pose.pose.position.y,
                           pose.pose.orientation.z,pose.pose.orientation.w])
        index=len(self.goals)
        start=time.monotonic()
        while not self.stop_event.is_set():
            if handle.is_cancel_requested:
                self.cancels+=1
                handle.canceled()
                return NavigateToPose.Result()
            if index>=2 and time.monotonic()-start>.7:
                handle.succeed()
                return NavigateToPose.Result()
            feedback=NavigateToPose.Feedback()
            feedback.current_pose=pose
            handle.publish_feedback(feedback)
            self.stop_event.wait(.03)
        handle.abort()
        return NavigateToPose.Result()

    def run_background(self):
        self.test_executor=MultiThreadedExecutor(num_threads=3)
        self.test_executor.add_node(self)
        self.thread=threading.Thread(target=self.test_executor.spin,daemon=True)
        self.thread.start()

    def close(self):
        self.stop_event.set()
        self.test_executor.shutdown(timeout_sec=2.)
        self.thread.join(timeout=2.)
        self.destroy_node()
