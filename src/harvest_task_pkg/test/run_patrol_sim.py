"""Isolated ROS simulation of real tracker FK, moving camera and supervisor.

No hardware backend or crawler transport is launched. Run from the sourced
workspace with ~/yolo26_env active. Artifacts go in workspace/patrol_validation.
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import argparse

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import yaml


ROOT=Path(__file__).resolve().parents[3]


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--navigation',action='store_true')
    parser.add_argument('--multiple',action='store_true')
    parser.add_argument('--blind',action='store_true')
    args=parser.parse_args()
    out=ROOT/'patrol_validation_20261123'/('navigation' if args.navigation else 'multiple' if args.multiple else 'blind' if args.blind else 'stationary')
    out.mkdir(exist_ok=True,parents=True)
    tracking=yaml.safe_load((ROOT/'src/vision_pkg/config/vision_xy_tracking.yaml').read_text())
    mission=yaml.safe_load((ROOT/'src/harvest_task_pkg/config/patrol_approach.yaml').read_text())
    tracking['initial_joints_deg']=mission['mechanism']['exploration_joints_deg']
    tracking['z_tracking']['sim_initial_position_m']=.005
    tracking['y_stage_tracking']['sim_speed_m_s']=.05
    tracking.setdefault('simulation',{})['initial_target_camera_m']=[.025,-.025,.25]
    if args.multiple:
        mission['simulation']['targets_camera_m']=[[x,y,.25] for y in (-.039,-.021) for x in (.007,.025,.043)]
    if args.blind:
        mission['simulation']['depth_available_below_m']=.20
    mission['mechanism']['minimum_return_duration_sec']=.5
    mission['memory']['visited_ttl_sec']=90. if args.navigation else .5
    if args.navigation:
        mission['navigation']['waypoints']=[dict(x=1.,y=2.,yaw=.3),dict(x=3.,y=4.,yaw=.5)]
    for name,data in [('tracking.yaml',tracking),('mission.yaml',mission)]:
        (out/name).write_text(yaml.safe_dump(data,sort_keys=False))
    os.environ['ROS_DOMAIN_ID']='184' if args.navigation else '185' if args.multiple else '186' if args.blind else '183'
    os.environ['ROS_LOCALHOST_ONLY']='1'
    env=os.environ.copy()
    env['ROS_LOG_DIR']=str(out/'ros_logs')
    log=(out/'closed_loop.log').open('w')
    command=['ros2','launch','my_nav_package','patrol_approach.launch.py',
        'mode:='+('navigation' if args.navigation else 'stationary'),
        'start_crawler:=false','start_lidar:=false','start_navigation:=false','start_rviz:=false',
        'backend:=sim','synthetic_camera:=true','show_window:=false',
        'hook_observation_enabled:=false',  # Existing approach/return compatibility scenario.
        'auto_start:=false',f'config_file:={out/"mission.yaml"}',f'tracking_config:={out/"tracking.yaml"}']
    process=subprocess.Popen(command,cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init()
    fixture=None
    if args.navigation:
        from patrol_nav_fixture import NavigationFixture
        fixture=NavigationFixture()
        fixture.run_background()
    node=Node('patrol_validation_observer')
    states=[]
    diag=[]
    vision=[]
    pub=node.create_publisher(String,'/patrol/key',1)
    node.create_subscription(String,'/patrol/state',lambda m:states.append(json.loads(m.data)),100)
    node.create_subscription(String,'/arm_xy/diagnostics',lambda m:diag.append(json.loads(m.data)),100)
    node.create_subscription(String,'/vision/servo_diagnostics',lambda m:vision.append(json.loads(m.data)),100)
    start=time.monotonic()
    begun=False
    continued=set()
    holds=set()
    reason=None
    try:
        while time.monotonic()-start<100:
            rclpy.spin_once(node,timeout_sec=.05)
            if process.poll() is not None:
                raise AssertionError('launch exited; inspect closed_loop.log')
            if not states:
                continue
            s=states[-1]
            if time.monotonic()-start>3 and not begun:
                assert all(v['state']=='IDLE' for v in states)
                assert all(v.get('tracker',{}).get('joints') is None for v in states if v.get('tracker'))
                # A c during IDLE must not be reserved for later.
                pub.publish(String(data='c'))
                pub.publish(String(data='s'))
                begun=True
            if s['state']=='FAULT':
                raise AssertionError(s['reason'])
            if s['state']=='HOLD':
                holds.add(s['cycle'])
                assert s['tracker']['stopped']
                if s['cycle'] not in continued:
                    # Ensure the hold persists and isn't advanced by an old c.
                    at=time.monotonic()
                    while time.monotonic()-at<.7:
                        rclpy.spin_once(node,timeout_sec=.05)
                    assert states[-1]['state']=='HOLD'
                    continued.add(s['cycle'])
                    pub.publish(String(data='c'))
            completed=(len(holds)>=2 if fixture is None else
                len(holds)>=1 and len(fixture.goals)>=2 and s['route_index']==1)
            if completed and s['state']=='PATROL':
                assert s['tracker']['exploration_ready']
                if fixture is not None:
                    assert fixture.goals[0]==fixture.goals[1],fixture.goals
                    assert fixture.cancels>=1
                pub.publish(String(data=' '))
                reason=('same interrupted Nav2 goal reissued and reached before advancing route' if fixture
                    else 'two FK/camera closed-loop cycles and measured returns completed')
                break
        assert reason, 'simulation did not complete requested cycles'
        for _ in range(15):
            rclpy.spin_once(node,timeout_sec=.05)
        assert states[-1]['state']=='STOPPED'
        assert not states[-1]['mobility_permitted']
        max_members=max([len(v.get('cluster_members',[])) for v in vision],default=0)
        if args.multiple:
            assert max_members==6
        if args.blind:
            assert any(v.get('approach_mode')=='IMAGE_APPROACH' for v in vision)
            assert any(v.get('approach_mode')=='DEPTH_CONTROL' for v in vision)
        active=[v for v in diag if v.get('reason')=='tracking']
        periods=[v['period_sec'] for v in diag if v.get('period_sec') is not None]
        captures=sorted({v['capture_stamp'] for v in vision if v.get('capture_stamp')})
        ages=[v['goal_age_sec'] for v in active if v.get('goal_age_sec') is not None]
        hold_states=[s for s in states if s['state']=='HOLD']
        assert all(s['base_stopped'] for s in states if s['state'] in ('APPROACH','SETTLING','HOLD'))
        assert not any(s['mobility_permitted'] for s in states if s['state']!='PATROL')
        summary=dict(result='PASS',detail=reason,cycles=sorted(holds),elapsed_sec=time.monotonic()-start,
            state_transitions=[s['state'] for i,s in enumerate(states) if i==0 or s['state']!=states[i-1]['state']],
            tracker_samples=len(diag),vision_samples=len(vision),
            tracking_compute_max_ms=max([v.get('compute_sec',0)*1000 for v in active],default=0),
            tracking_compute_over_100ms=sum(v.get('compute_sec',0)>.1 for v in active),
            diagnostic_period_mean_ms=sum(periods)/len(periods)*1000 if periods else None,
            diagnostic_period_max_ms=max(periods)*1000 if periods else None,
            diagnostic_period_over_100ms=sum(p>.1 for p in periods),
            goal_age_mean_ms=sum(ages)/len(ages)*1000 if ages else None,
            goal_age_max_ms=max(ages)*1000 if ages else None,
            synthetic_camera_rate_hz=(len(captures)-1)/(captures[-1]-captures[0]) if len(captures)>1 else None,
            maximum_group_members=max_members,
            image_only_approach_observed=any(v.get('approach_mode')=='IMAGE_APPROACH' for v in vision),
            held_pixel_errors=[s['observation']['pixel_error'] for s in hold_states[::5]],
            held_distances_m=[s['observation']['depth_m'] for s in hold_states[::5]],
            final_state=states[-1])
        if fixture is not None:
            summary['nav_goals']=fixture.goals
            summary['nav_cancels']=fixture.cancels
        (out/'summary.json').write_text(json.dumps(summary,indent=2))
        failure=out/'failure.json'
        if failure.exists():
            failure.unlink()
        (out/'states.json').write_text(json.dumps(states,indent=2))
        print(json.dumps({k:v for k,v in summary.items() if k!='final_state'},indent=2),flush=True)
    except Exception as exc:
        (out/'failure.json').write_text(json.dumps(dict(error=str(exc),last_state=states[-1] if states else None),indent=2))
        raise
    finally:
        if rclpy.ok():
            pub.publish(String(data=' '))
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL)
                process.wait()
        node.destroy_node()
        if fixture is not None:
            fixture.close()
        if rclpy.ok():
            rclpy.shutdown()
        log.close()


if __name__=='__main__':
    main()
