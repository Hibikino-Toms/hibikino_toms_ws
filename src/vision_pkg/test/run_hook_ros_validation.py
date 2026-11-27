"""ROS bundle, exact capture TF, marker, stop and held-handover validation.

Run with ROS_DOMAIN_ID set to an unused domain. Only the new read-only node is
started. No motor services/clients are created, even for the virtual fixture.
"""
import json
import signal
import subprocess
import time
from pathlib import Path
import numpy as np
import pyrealsense2 as rs
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Image,PointCloud2
from visualization_msgs.msg import MarkerArray
from tf2_ros import StaticTransformBroadcaster
from scipy.spatial.transform import Rotation
from vision_pkg.hook.fixture import Renderer
from vision_pkg.hook.io import ObservationPublisher


def main():
    rclpy.init();node=Node('hook_ros_test_input')
    source=ObservationPublisher(node);key=node.create_publisher(String,'/harvest_hook/key',1)
    handover=node.create_publisher(String,'/patrol/state',1)
    seen=dict(diagnostics=0,candidates=0,cloud=0,overlay=0,markers=0,ready=0);latest={}
    def diagnostic(msg):
        payload=json.loads(msg.data);latest.update(payload)
        seen['diagnostics']+=1;seen['candidates']+=bool(payload.get('candidates'))
    subs=[node.create_subscription(String,'/harvest_hook/diagnostics',diagnostic,10),
          node.create_subscription(String,'/harvest_hook/result',lambda m:seen.__setitem__('ready',seen['ready']+1),10)]
    for name,typ in [('cloud',PointCloud2),('overlay',Image),('markers',MarkerArray)]:
        subs.append(node.create_subscription(typ,'/harvest_hook/'+name,
                    lambda m,k=name:seen.__setitem__(k,seen[k]+1),10))
    centre=np.array([0.,.45,.22]);renderer=Renderer(np.array([0.,.17,.22]),centre)
    renderer.ellipsoid(centre,[.024]*3,(20,35,200),1)
    renderer.tube(np.array([centre+[0,0,.023],centre+[0,0,.065]]),[.003,.003],(40,160,35),101)
    frame=renderer.frame(1.,{})
    broadcaster=StaticTransformBroadcaster(node)
    tf=TransformStamped();tf.header.frame_id='hook_map';tf.child_frame_id='d405_color_optical'
    tf.header.stamp=node.get_clock().now().to_msg()
    p=renderer.t[:3,3];q=Rotation.from_matrix(renderer.t[:3,:3]).as_quat()
    tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z=map(float,p)
    tf.transform.rotation.x,tf.transform.rotation.y,tf.transform.rotation.z,tf.transform.rotation.w=map(float,q)
    broadcaster.sendTransform(tf)
    intr=rs.intrinsics();intr.width=640;intr.height=480;intr.fx=intr.fy=435.;intr.ppx=319.5;intr.ppy=239.5
    folder=Path.cwd()/'hook_trials_20261124';folder.mkdir(exist_ok=True)
    stream=(folder/'ros_bundle_validation.log').open('w')
    child=subprocess.Popen(['ros2','launch','vision_pkg','hook_observation.launch.py','source:=ros',
        'show_window:=false','rviz:=false','allow_camera_local:=false'],stdout=stream,stderr=subprocess.STDOUT)
    started=time.monotonic();last_send=0;selected=False;accepted=False
    try:
        while time.monotonic()-started<15:
            rclpy.spin_once(node,timeout_sec=.025)
            if source.packet.get_subscription_count() and time.monotonic()-last_send>.2:
                stamp=node.get_clock().now().nanoseconds/1e9
                source.publish(frame.rgb,frame.depth,intr,stamp,frame.detections,synthetic=True)
                last_send=time.monotonic()
            if seen['diagnostics'] and not selected:
                key.publish(String(data='select:319:239'));selected=True
            if seen['candidates'] and not accepted:
                # An old notification must not be accepted, then a new stopped
                # handover must be accepted exactly once.
                payload=dict(stamp=0,session='test',cycle=1,state='HOLD',
                    reason='approach_complete; c returns to saved patrol goal',
                    tracker=dict(stopped=True),base_stopped=True,navigation_idle=True)
                handover.publish(String(data=json.dumps(payload)))
                for _ in range(5):rclpy.spin_once(node,timeout_sec=.025)
                assert seen['ready']==0
                payload['stamp']=node.get_clock().now().nanoseconds/1e9
                handover.publish(String(data=json.dumps(payload)));accepted=True
            if seen['ready'] and seen['candidates']>=2:break
        assert seen['candidates'] and seen['ready']==1,seen
        assert all(seen[k]>0 for k in ('cloud','markers','overlay')),seen
        assert latest['simulated'] is True
        assert not latest['motion_permitted']
        publishers=node.get_publisher_names_and_types_by_node('hook_observer','/')
        assert all('/goal' not in topic and 'cmd_vel' not in topic for topic,_ in publishers)
        key.publish(String(data=' '))
        report=dict(received=seen,publishers=publishers,mode='simulated_RGBD_bundle',
                    status=latest['status'],no_actuator_topics=True)
        (folder/'ros_bundle_validation.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2))
    finally:
        child.send_signal(signal.SIGINT)
        try:child.wait(timeout=8)
        except subprocess.TimeoutExpired:child.terminate();child.wait(timeout=5)
        stream.close();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
