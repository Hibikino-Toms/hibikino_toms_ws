"""Real pseudo-terminal + ROS: Ctrl+C must send stop before context shutdown."""
import os
import pty
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def test_keyboard_client_ctrl_c_sends_stop_and_exits_cleanly(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID','187')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY','1')
    rclpy.init()
    node=Node('patrol_keyboard_test')
    received=[]
    node.create_subscription(String,'/patrol/key',lambda msg:received.append(msg.data),10)
    master,slave=pty.openpty()
    child=subprocess.Popen([sys.executable,'-c',
        'from harvest_task_pkg.patrol_keys import main; main()'],stdin=slave,
        stdout=subprocess.PIPE,stderr=subprocess.STDOUT,env=os.environ.copy())
    os.close(slave)
    try:
        until=time.monotonic()+6.
        while time.monotonic()<until and not node.get_publishers_info_by_topic('/patrol/key'):
            rclpy.spin_once(node,timeout_sec=.03)
        assert child.poll() is None
        os.write(master,b'c')
        until=time.monotonic()+3.
        while time.monotonic()<until and 'c' not in received:
            rclpy.spin_once(node,timeout_sec=.03)
        assert 'c' in received
        child.send_signal(signal.SIGINT)
        until=time.monotonic()+4.
        while time.monotonic()<until and child.poll() is None:
            rclpy.spin_once(node,timeout_sec=.03)
        for _ in range(5):
            rclpy.spin_once(node,timeout_sec=.03)
        output=child.communicate(timeout=1.)[0].decode()
        assert child.returncode==0,output
        assert ' ' in received
    finally:
        if child.poll() is None:
            child.kill()
            child.wait()
        os.close(master)
        node.destroy_node()
        rclpy.shutdown()
