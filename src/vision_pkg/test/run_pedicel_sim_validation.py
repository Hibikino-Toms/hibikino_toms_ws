"""Isolated ROS-domain integration validation; starts simulation only."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import argparse
import math
import statistics
import rclpy
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--severed', action='store_true')
    parser.add_argument('--abort-at', choices=['ARM_MOVING', 'INSERTING', 'CLOSING'])
    parser.add_argument('--stale-at', choices=['ARM_MOVING', 'INSERTING', 'CLOSING'])
    options = parser.parse_args()
    os.environ['ROS_DOMAIN_ID'] = '92'
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    log = Path('/tmp/pedicel_sim_validation.log')
    with log.open('w') as output:
        proc = subprocess.Popen(['ros2','launch','vision_pkg','vision_pedicel_cutting.launch.py',
            'mode:=sim','show_window:=false', 'simulate_severance:='+str(options.severed).lower()], stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        rclpy.init()
        node = rclpy.create_node('pedicel_validation_observer')
        seen, result, scenes = [], [], []
        selected = False
        select = node.create_publisher(String,'/harvest_cut/select',1)
        stop = node.create_publisher(String,'/harvest_cut/stop',1)
        actual_times, yaws, vision_times = [], [], []
        compute_times, ee_messages = [], []
        def actual(msg):
            actual_times.append(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
            yaws.append(2*math.atan2(msg.pose.orientation.z,msg.pose.orientation.w))
        node.create_subscription(PoseStamped,'/arm_xy/actual',actual,1)
        node.create_subscription(String,'/vision/servo_diagnostics',lambda m:vision_times.append(time.monotonic()),1)
        node.create_subscription(String,'/arm_xy/diagnostics',lambda m:compute_times.append(json.loads(m.data)['compute_sec']),1)
        node.create_subscription(String,'/end_effector/auto/state',lambda m:ee_messages.append(json.loads(m.data)),1)
        aborted = False
        suspended = None
        def state(msg):
            data = json.loads(msg.data)
            if not seen or seen[-1] != data['phase']:
                seen.append(data['phase'])
                print('phase',data['phase'],data['reason'],flush=True)
        node.create_subscription(String,'/harvest_cut/state',state,10)
        node.create_subscription(String,'/harvest_cut/result',lambda m:result.append(json.loads(m.data)),10)
        node.create_subscription(String,'/harvest_cut/scene',lambda m: scenes.append(json.loads(m.data)),1)
        started = time.monotonic()
        try:
            while time.monotonic()-started < 115 and proc.poll() is None and not result:
                rclpy.spin_once(node,timeout_sec=.05)
                if seen and seen[-1]=='APPROACH' and scenes and select.get_subscription_count() and not selected:
                    select.publish(String(data='[320,240]'))
                    selected = True
                if options.abort_at and options.abort_at in seen and not aborted:
                    stop.publish(String(data='validation_stop'))
                    aborted = True
                if options.stale_at and options.stale_at in seen and suspended is None:
                    children = subprocess.check_output(['pgrep', '-P', str(proc.pid), '-f', '/vision_service_realtime'], text=True).split()
                    assert len(children) == 1, children
                    suspended = int(children[0])
                    os.kill(suspended, signal.SIGSTOP)  # No new camera observations.
            intervals = [b-a for a,b in zip(actual_times,actual_times[1:])]
            # Wait for post-result telemetry, not just an accepted STOP request.
            until = time.monotonic()+.5
            while time.monotonic() < until:
                rclpy.spin_once(node,timeout_sec=.02)
            summary = dict(phases=seen,result=result[-1] if result else None,
                last_scene_reason=scenes[-1]['reason'] if scenes else None,
                actual_rate_hz=None if not intervals else 1/statistics.mean(intervals),
                actual_max_interval_sec=max(intervals, default=0),
                intervals_over_100ms=sum(dt>.1 for dt in intervals),
                arm_compute_mean_sec=statistics.mean(compute_times) if compute_times else None,
                arm_compute_max_sec=max(compute_times,default=0),
                final_ee_drive=ee_messages[-1]['drive'] if ee_messages else None,
                yaw_span_rad=max(yaws,default=0)-min(yaws,default=0),
                vision_diagnostic_rate_hz=(len(vision_times)-1)/(vision_times[-1]-vision_times[0]) if len(vision_times)>1 else None,
                elapsed_sec=time.monotonic()-started)
            print(json.dumps(summary,ensure_ascii=False),flush=True)
            assert result, 'no result; inspect /tmp/pedicel_sim_validation.log'
            expected = 'ABORTED' if options.abort_at or options.stale_at else 'CUT_CONFIRMED_VISUAL' if options.severed else 'CUT_RESULT_UNKNOWN'
            assert result[-1]['result']==expected, result[-1]
            if not options.abort_at and not options.stale_at:
                assert result[-1]['blade_closed'], result[-1]
                assert result[-1]['retreated'] == options.severed, result[-1]
            else:
                assert not result[-1]['blade_closed'] and not result[-1]['retreated'], result[-1]
            assert summary['yaw_span_rad'] < .01, summary
            assert summary['final_ee_drive'] == [0,0,0,0], summary
        finally:
            if suspended is not None:
                os.kill(suspended, signal.SIGCONT)
            if proc.poll() is None:
                # Signal launch only: it forwards one SIGINT to each node.
                proc.send_signal(signal.SIGINT)
                try:proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL)
                    proc.wait()
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
