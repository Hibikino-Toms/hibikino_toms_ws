"""Offline real-record consensus + FK view paths + ROS state handshake.

No camera/serial is opened. Mechanism telemetry in the handshake is a fixture;
the orbit and quintic joint commands are evaluated separately with actual FK.
"""
import copy
import json
import math
import os
from pathlib import Path
import time
import numpy as np
import yaml

ROOT=Path(__file__).resolve().parents[3]
OUT=ROOT/'hook_trials_20261124/patrol_integration_20261124'
DATA=ROOT/'hook_trials_20261124/real_20261124_100154/aim_stability_20261124'


def offline(cfg,robot):
    from vision_pkg.hook.consensus import AimWindow
    from arm_controller_pkg.modules.patrol_view import camera_pose,orbit
    from arm_controller_pkg.modules.ik_solver_arm3 import InverseKinematicsSolver
    from arm_controller_pkg.modules.joint_startup import JointStartup
    answers=[]
    for name in ('lower_fruit','upper_fruit'):
        records=[json.loads(l) for l in (DATA/(name+'.jsonl')).read_text().splitlines()]
        for start in (5.,10.,15.,20.,25.,30.):
            w=AimWindow(cfg,0.)
            for r in records:
                t=r['stamp']-records[0]['stamp']-start
                if 0<=t<=cfg['capture_sec']:w.add(r,t)
            a=w.finish(cfg['capture_sec'])
            answers.append(dict(fruit=name,start_sec=start,**a))
    example=next(json.loads(l) for l in (DATA/'lower_fruit.jsonl').read_text().splitlines()
                 if json.loads(l).get('candidates'))
    checks={}
    w=AimWindow(cfg,0.)
    for i in range(100):w.add(example,.01*i)
    checks['same_exposure_counted_once']=len(w.samples)==1
    w=AimWindow(cfg,0.)
    for i in range(12):
        r=copy.deepcopy(example);r['stamp']+=i
        r['candidates'][0]['contact_m']=np.asarray(r['candidates'][0]['contact_m'])+np.array([i*.02,0,0])
        w.add(r,i*.4)
    checks['dispersed_aim_rejected']=not w.finish(5.)['accepted']
    checks['stale_last_aim_rejected']=not w.finish(7.)['accepted']
    solver=InverseKinematicsSolver(dict(robot['ik_solver_params'],joint_limits_deg=robot['joint_limits_deg']))
    q=np.radians([30,80,-20]);front=camera_pose(solver,q,0,.005,robot['target'])
    centre=front[:3,3]+front[:3,2]*.15
    paths=[]
    for angle in (20,-20):
        points=orbit(solver,q,0,.005,robot['target'],centre,front,angle,cfg)
        move=JointStartup(points,solver.limits,cfg['view_velocity_rad_s'],cfg['view_acceleration_rad_s2'],
            cfg['view_segment_min_sec'],cfg['view_timeout_sec'],math.radians(1))
        commands=[q.copy()];now=0.;done=False
        while not done and now<cfg['view_timeout_sec']:
            command,done=move.step(q,now)
            q=np.asarray(command);commands.append(q.copy());now+=.02
        assert done
        velocity=np.diff(commands,axis=0)/.02
        acceleration=np.diff(velocity,axis=0)/.02
        matrix=camera_pose(solver,q,0,.005,robot['target'])
        forward=(centre-matrix[:3,3])[:2];forward/=np.linalg.norm(forward)
        actual=matrix[:2,2]/np.linalg.norm(matrix[:2,2])
        assert np.max(abs(velocity))<=cfg['view_velocity_rad_s']+.001
        assert np.max(abs(acceleration))<=cfg['view_acceleration_rad_s2']+.005
        assert np.arccos(np.clip(forward@actual,-1,1))<.003
        paths.append(dict(angle_deg=angle,segments=len(points),virtual_elapsed_sec=now,
            maximum_velocity_rad_s=float(np.max(abs(velocity))),
            maximum_acceleration_rad_s2=float(np.max(abs(acceleration))),final_joints_deg=np.degrees(q).tolist()))
    q=np.radians([10,110,-30]);front=camera_pose(solver,q,0,.005,robot['target'])
    centre=front[:3,3]+front[:3,2]*.15
    try:
        orbit(solver,q,0,.005,robot['target'],centre,front,20,cfg)
        checks['joint_limit_view_rejected']=False
    except ValueError:
        checks['joint_limit_view_rejected']=True
    assert all(checks.values()),checks
    return dict(real_record_windows=answers,guards=checks,FK_paths=paths)


def handshake(mission_path,hook_path):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from geometry_msgs.msg import TransformStamped
    from harvest_task_pkg.patrol_supervisor import PatrolSupervisor
    from vision_pkg.hook.node import HookObserver
    from vision_pkg.hook.data import load_frame
    args=['--ros-args']
    for k,v in {'patrol_supervisor:config_file':str(mission_path),
                'patrol_supervisor:hook_observation_enabled':'true','patrol_supervisor:keyboard':'false',
                'hook_observer:config_file':str(hook_path),'hook_observer:mission_config':str(mission_path),
                'hook_observer:source':'ros','hook_observer:show_window':'false',
                'hook_observer:fixed_frame':'tracking_base','hook_observer:allow_camera_local':'false'}.items():
        args+=['-p',k+':='+v]
    rclpy.init(args=args)
    p=PatrolSupervisor();o=HookObserver()
    p.timer.cancel();o.timer.cancel();o.patrol.timer.cancel()
    executor=SingleThreadedExecutor();executor.add_node(p);executor.add_node(o)
    t=TransformStamped();t.header.frame_id='tracking_base';t.child_frame_id='d405_color_optical';t.transform.rotation.w=1.
    o.tf.set_transform_static(t,'offline_fixture')
    events=[]
    o.create_subscription(String,'/patrol/state',lambda m:events.append(json.loads(m.data)),20)
    p.state='HOLD';p.request_mode='HOLD';p.request_id=1;p.cycle=1
    p.target=dict(id=1,normalized_center=[.5,.5]);p.selection_context=([0,0,0],[0,0,0,0,0])
    p.tracker_boot='fixture_tracker';p.vision_boot='fixture_vision'
    p.route=[dict(x=1,y=2,yaw=.3),dict(x=3,y=4,yaw=.5)];p.route_index=1
    p.resume_goal=copy.deepcopy(p.route[1]);saved=copy.deepcopy(p.resume_goal)
    def flush():
        for _ in range(12):executor.spin_once(timeout_sec=0.)
    def telemetry(arrived=False):
        now=p.ros_time()
        p.tracker_callback(String(data=json.dumps(dict(stamp=now,boot_id=p.tracker_boot,
            session=p.session,cycle=p.cycle,request=p.request_id,mode=p.request_mode,
            measurement_stamp=now,stopped=True,arrived=arrived,fault=None,yaw=math.pi/2))))
        p.scene_callback(String(data=json.dumps(dict(stamp=now,capture_stamp=now,boot_id=p.vision_boot,
            selected=dict(box=[0,0,640,480])))))
    def step(arrived=False):
        telemetry(arrived);p.tick();flush();o.patrol.tick();flush()
    files=sorted((DATA.parent/'frames').glob('*.json'))
    try:
        for file in files[3:9]:
            step();f=load_frame(file);f.stamp=p.ros_time()-.07;o.consume(f);o.patrol.tick();flush();time.sleep(.03)
        o.pipeline.select(280,392)
        f=load_frame(files[9]);f.stamp=p.ros_time()-.01;o.consume(f);o.patrol.tick();flush();step()
        assert p.service('observe_hook',Trigger.Response()).success, (p.state,p.expected_tracker('HOLD'),p.hook_fresh(),o.last_result.get('reason'),o.patrol.selected)
        assert not p.service('continue',Trigger.Response()).success
        start=time.monotonic();feed=0
        replay=[load_frame(f) for f in files[20:36]]
        while time.monotonic()-start<6.8 and p.state=='HOOK_OBSERVING':
            step()
            elapsed=time.monotonic()-start
            if feed<len(replay) and elapsed>=feed*.32:
                frame=replay[feed];frame.stamp=p.ros_time()-.01;feed+=1
                o.consume(frame)
            time.sleep(.015)
        step()
        assert p.state=='HOOK_CONFIRMED',(p.state,p.reason,o.patrol.outcome)
        count=p.hook_confirmed['count']
        f=load_frame(files[35]);f.stamp=p.ros_time()-.01;o.consume(f)
        import cv2
        cv2.imwrite(str(OUT/'confirmed_overlay.jpg'),o.image)
        assert np.any(np.all(o.image[50:76]==[0,255,0],axis=2))
        assert p.service('continue',Trigger.Response()).success and p.state=='RETURNING'
        step(arrived=True)
        assert p.state=='PATROL' and p.route_index==1 and p.resume_goal==saved
        # Exercise the fallback protocol using explicitly simulated outcomes.
        p.state='HOLD';p.request_mode='HOLD';p.target=dict(id=1);p.cycle=2;p.request_id+=1
        telemetry();p.hook_boot='fixture_observer';p.hook_reference=dict(centre_m=[0,.3,0],front_camera=np.eye(4).tolist())
        p.hook_view_index=0;p.hook_capture();angles=[]
        for index in range(3):
            telemetry()
            p.hook_callback(String(data=json.dumps(dict(stamp=p.ros_time(),session=p.session,cycle=p.cycle,
                request=p.request_id,observer_boot=p.hook_boot,outcome=dict(accepted=False,reason='fixture_unstable')))))
            p.step(time.monotonic())
            if index<2:
                assert p.state=='HOOK_MOVING'
                angles.append(p.hook_view['angle_deg'])
                telemetry(arrived=True);p.step(time.monotonic());assert p.state=='HOOK_OBSERVING'
        assert angles==[20.,-20.] and p.state=='HOOK_FAILED'
        assert not p.service('continue',Trigger.Response()).success
        assert p.service('return_without_aim',Trigger.Response()).success
        p.state='HOOK_MOVING';p.service('stop',Trigger.Response())
        assert p.state=='STOPPED' and p.request_mode=='STOP'
        return dict(real_RGBD_replay_retimed=True,confirmed_sample_count=count,confirmed_overlay_verified=True,
                    early_c_rejected=True,c_returns_after_confirmation=True,saved_nav_goal_preserved=True,
                    fallback_angles_deg=angles,failed_c_rejected=True,explicit_failed_return=True,space_stops=True,
                    telemetry='simulated fixture, not actual actuator movement',events=events)
    finally:
        executor.shutdown();o.close();o.destroy_node();p.destroy_node();rclpy.shutdown()


def simulated_tracker(mission_path,robot):
    """Exercise the actual VIEW control timer and simulated motor transports."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    from arm_controller_pkg.arm_controller_patrol_tracker import PatrolTracker
    from arm_controller_pkg.modules.patrol_view import camera_pose
    mission=yaml.safe_load(mission_path.read_text())
    mission['mechanism']['exploration_joints_deg']=[30.,80.,-20.]
    mission['mechanism']['minimum_return_duration_sec']=.5
    robot=copy.deepcopy(robot)
    robot['initial_joints_deg']=[30.,80.,-20.]
    robot['z_tracking']['sim_initial_position_m']=.005
    for name,cfg in [('sim_mission.yaml',mission),('sim_robot.yaml',robot)]:
        (OUT/name).write_text(yaml.safe_dump(cfg))
    rclpy.init(args=['--ros-args','-p',f'config_file:={OUT/"sim_robot.yaml"}',
        '-p',f'mission_config:={OUT/"sim_mission.yaml"}','-p','backend:=sim',
        '-p','z_tracking_enabled:=true','-p','defer_hardware_open:=true','-p','frame_id:=tracking_base'])
    node=PatrolTracker();ex=SingleThreadedExecutor();ex.add_node(node)
    samples=[]
    def run(mode,request,view=None):
        started=time.monotonic()
        while time.monotonic()-started<90:
            now=node.get_clock().now().nanoseconds/1e9
            node.command_callback(String(data=json.dumps(dict(session='offline_tracker_fixture',cycle=1,
                request=request,stamp=now,tracker_boot=node.boot_id,vision_boot='fixture_vision',mode=mode,
                target_id=1,hook_view=view))))
            ex.spin_once(timeout_sec=.04)
            if node.activation_failed:raise AssertionError(node.fault_detail)
            if node.last_measured_q is not None:
                samples.append(dict(time=time.monotonic(),mode=node.mode,request=request,
                    measured=list(node.last_measured_q),command=list(node.last_command),
                    y=node.stage_position(),z=node.current_z()))
            if (node.mode==mode and node.applied==('offline_tracker_fixture',1,request)
                    and node.arrived and node.stopped):
                return time.monotonic()-started
        raise AssertionError('simulated tracker '+mode+' timeout')
    try:
        initialization=run('RETURN',1)
        y,z=node.stage_position(),node.current_z()
        front=camera_pose(node.solver,node.last_measured_q,y,z,robot['target'])
        centre=front[:3,3]+front[:3,2]*.15
        elapsed=[]
        for request,angle in ((2,20.),(3,-20.)):
            duration=run('VIEW',request,dict(centre_m=centre.tolist(),front_camera=front.tolist(),angle_deg=angle))
            elapsed.append(dict(angle_deg=angle,elapsed_sec=duration,joints=node.last_measured_q))
            current=camera_pose(node.solver,node.last_measured_q,y,z,robot['target'])
            a=math.atan2(front[1,3]-centre[1],front[0,3]-centre[0])
            b=math.atan2(current[1,3]-centre[1],current[0,3]-centre[0])
            assert abs(node.solver.wrap(b-a-math.radians(angle)))<.005
        view_samples=[s for s in samples if s['mode']=='VIEW']
        assert all(abs(s['y']-y)<1e-6 and abs(s['z']-z)<1e-6 for s in view_samples)
        (OUT/'simulated_view_commands.json').write_text(json.dumps(samples,indent=2))
        return dict(initialization_sec=initialization,views=elapsed,Y_Z_fixed=True,
                    transports='actual SimulatedBackend and SimulatedZBackend; no physical ports')
    finally:
        ex.shutdown();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    os.environ['ROS_DOMAIN_ID']='198';os.environ['ROS_LOCALHOST_ONLY']='1'
    OUT.mkdir(parents=True,exist_ok=True)
    os.environ['ROS_LOG_DIR']=str(OUT/'ros_logs')
    mission=ROOT/'src/harvest_task_pkg/config/patrol_approach.yaml'
    robot=yaml.safe_load((ROOT/'src/vision_pkg/config/vision_xy_tracking.yaml').read_text())
    results=offline(yaml.safe_load(mission.read_text())['hook_observation'],robot)
    results['handshake']=handshake(mission,ROOT/'src/vision_pkg/config/hook_observation.yaml')
    results['simulated_tracker']=simulated_tracker(mission,robot)
    results['physical_motion_performed']=False
    (OUT/'summary.json').write_text(json.dumps(results,indent=2))
    print('PASS: '+str(OUT/'summary.json'))
