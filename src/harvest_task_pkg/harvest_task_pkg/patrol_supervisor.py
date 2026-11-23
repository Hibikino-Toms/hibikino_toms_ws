"""Nonblocking Nav2 patrol -> visual group approach -> hold -> same Nav2 goal.

Owns the cmd_vel -> cmd_vel_cr gate. It never accesses motor ports or runs
inference. All requests carry a boot session, cycle and monotonic request ID.
"""
import copy
import json
import math
import select
import sys
import termios
import time
import tty
import uuid

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

from .patrol_core import ArrivalGate, TargetMemory, choose_group
from .patrol_settings import validate


class PatrolSupervisor(Node):
    def __init__(self):
        super().__init__('patrol_supervisor')
        self.declare_parameter('config_file','')
        self.declare_parameter('mode','stationary')
        self.declare_parameter('backend','sim')
        self.declare_parameter('keyboard',True)
        self.declare_parameter('auto_start',False)
        with open(self.get_parameter('config_file').value,encoding='utf-8') as stream:
            self.cfg=validate(yaml.safe_load(stream))
        self.mode=self.get_parameter('mode').value
        if self.mode not in ('stationary','navigation'):
            raise ValueError('mode must be stationary or navigation')
        self.sim=self.get_parameter('backend').value=='sim'
        self.nc=self.cfg['navigation']
        self.pc=self.cfg['patrol']
        self.session=uuid.uuid4().hex
        self.cycle=0
        self.request_id=0
        self.state='IDLE'
        self.reason='start_required'
        self.started=time.monotonic()
        self.request_mode='STOP'
        self.tracker=None
        self.scene=None
        self.tracker_boot=self.vision_boot=None
        self.odom=None
        self.odom_still_since=None
        self.stationary_confirmed=self.sim and self.mode=='stationary'
        self.route=copy.deepcopy(self.nc['waypoints'])
        self.route_index=0
        self.nav_client=ActionClient(self,NavigateToPose,self.nc['action_name']) if self.mode=='navigation' else None
        self.nav_handle=None
        self.nav_send=None
        self.nav_cancel=None
        self.nav_token=0
        self.nav_sent_at=None
        self.nav_feedback_at=None
        self.resume_goal=None
        self.last_cmd=None
        self.target=None
        self.target_selected_at=None
        self.last_target_seen=None
        self.memory=TargetMemory(self.cfg['memory'])
        self.arrival=ArrivalGate(self.cfg['arrival'])
        self.completion_snapshot=None
        self.last_selection=-math.inf
        self.last_log=-math.inf
        self.timer_periods=[]
        self.previous_tick=None
        self.command_pub=self.create_publisher(String,'/patrol/command',1)
        self.state_pub=self.create_publisher(String,'/patrol/state',10)
        self.result_pub=self.create_publisher(String,'/patrol/result',10)
        self.navigation_event_pub=self.create_publisher(String,'/patrol/navigation_event',10)
        self.drive_pub=self.create_publisher(Twist,self.nc['output_velocity_topic'],1)
        self.tracker_sub=self.create_subscription(String,'/patrol/tracker_state',self.tracker_callback,1)
        self.scene_sub=self.create_subscription(String,'/patrol/scene',self.scene_callback,1)
        self.odom_sub=self.create_subscription(Odometry,self.nc['odom_topic'],self.odom_callback,qos_profile_sensor_data)
        self.vel_sub=self.create_subscription(Twist,self.nc['input_velocity_topic'],self.velocity_callback,1)
        self.waypoint_sub=self.create_subscription(PoseStamped,'/rviz_goal_pose',self.waypoint_callback,10)
        self.key_sub=self.create_subscription(String,'/patrol/key',lambda m:self.key(m.data),1)
        self.service_handles=[self.create_service(Trigger,'/patrol/'+name,
            lambda req,res,name=name:self.service(name,res)) for name in
            ('start','stop','continue','clear_fault','confirm_stationary')]
        self.terminal=None
        if self.get_parameter('keyboard').value and sys.stdin.isatty():
            self.terminal=termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
        self.timer=self.create_timer(1./self.pc['control_rate_hz'],self.tick)
        self.pending_start=bool(self.get_parameter('auto_start').value)
        self.get_logger().info('s=start; c=return from completed hold; Space=stop; r=clear to idle. '
            'Use /patrol/key or Trigger services when launch stdin is unavailable. '
            'Interrupted patrol resumes the SAME saved Nav2 goal/index.')

    def ros_time(self):
        return self.get_clock().now().nanoseconds/1e9

    def tracker_callback(self,msg):
        try:
            d=json.loads(msg.data)
            if not self.valid_stamp(d['stamp'],self.pc['status_timeout_sec']):
                return
            if self.tracker_boot and d['boot_id']!=self.tracker_boot and self.state!='IDLE':
                self.fault('tracker_restarted')
                return
            if self.tracker and d['stamp']<=self.tracker[0]['stamp']:
                return
            self.tracker_boot=d['boot_id']
            self.tracker=(d,time.monotonic())
        except (ValueError,KeyError,TypeError):
            return

    def scene_callback(self,msg):
        try:
            d=json.loads(msg.data)
            if not self.valid_stamp(d['stamp'],self.pc['status_timeout_sec']):
                return
            if self.vision_boot and d['boot_id']!=self.vision_boot and self.state!='IDLE':
                self.fault('vision_restarted')
                return
            if self.scene and d['stamp']<=self.scene[0]['stamp']:
                return
            self.vision_boot=d['boot_id']
            self.scene=(d,time.monotonic())
        except (ValueError,KeyError,TypeError):
            return

    def valid_stamp(self,stamp,timeout):
        return isinstance(stamp,(int,float)) and math.isfinite(stamp) and -.05<=self.ros_time()-stamp<=timeout

    def odom_callback(self,msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        t=msg.twist.twist
        vals=[p.x,p.y,q.x,q.y,q.z,q.w,t.linear.x,t.linear.y,t.linear.z,t.angular.x,t.angular.y,t.angular.z]
        if (not all(math.isfinite(v) for v in vals) or not self.valid_stamp(stamp,self.nc['odom_timeout_sec'])
                or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.01
                or self.odom and stamp<=self.odom[0]['stamp']):
            return
        now=time.monotonic()
        stopped=(math.sqrt(t.linear.x**2+t.linear.y**2+t.linear.z**2)<=self.nc['stop_linear_m_s']
                 and max(abs(t.angular.x),abs(t.angular.y),abs(t.angular.z))<=self.nc['stop_angular_rad_s'])
        gap=self.odom is not None and now-self.odom[1]>self.nc['odom_timeout_sec']
        if not stopped or gap:
            self.odom_still_since=None
        elif self.odom_still_since is None:
            self.odom_still_since=now
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.odom=(dict(stamp=stamp,pose=[p.x,p.y,yaw],frame=msg.header.frame_id,stopped=stopped),now)

    def velocity_callback(self,msg):
        vals=[msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z]
        if not all(math.isfinite(v) for v in vals):
            self.fault('nonfinite_navigation_velocity')
            return
        self.last_cmd=(msg,time.monotonic())

    def waypoint_callback(self,msg):
        if self.state not in ('IDLE','WAIT_ROUTE'):
            self.get_logger().warning('Waypoint edit rejected while patrol/cycle is active')
            return
        p,q=msg.pose.position,msg.pose.orientation
        if (msg.header.frame_id!=self.nc['frame_id'] or not all(math.isfinite(v) for v in
                (p.x,p.y,q.x,q.y,q.z,q.w)) or abs(q.x)>1e-3 or abs(q.y)>1e-3
                or abs(q.z*q.z+q.w*q.w-1)>1e-3):
            return
        self.route.append(dict(x=p.x,y=p.y,yaw=2*math.atan2(q.z,q.w)))
        self.get_logger().info(f'Patrol waypoint {len(self.route)} registered')

    def fresh(self,sample):
        return (sample is not None and time.monotonic()-sample[1]<=self.pc['status_timeout_sec']
                and self.valid_stamp(sample[0]['stamp'],self.pc['status_timeout_sec']))

    def base_stopped(self):
        if self.mode=='stationary':
            # Explicit stationary commissioning assumption, labelled in status.
            return self.stationary_confirmed
        return (self.odom is not None and time.monotonic()-self.odom[1]<=self.nc['odom_timeout_sec']
            and self.valid_stamp(self.odom[0]['stamp'],self.nc['odom_timeout_sec'])
            and self.odom_still_since is not None
            and time.monotonic()-self.odom_still_since>=self.nc['stop_confirm_sec'])

    def target_context(self):
        base=self.odom[0]['pose'] if self.odom is not None and time.monotonic()-self.odom[1]<self.nc['odom_timeout_sec'] else None
        if self.mode=='stationary' and self.stationary_confirmed:
            base=[0.,0.,0.]
        t=None if self.tracker is None else self.tracker[0]
        camera=None if not t or t.get('joints') is None else [*t['joints'],t['y_m'],t['z_m']]
        return base,camera

    def transition(self,state,reason,mode=None):
        self.state,self.reason,self.started=state,str(reason),time.monotonic()
        if mode is not None:
            self.request_mode=mode
        self.request_id+=1
        self.get_logger().info(f'Patrol cycle={self.cycle} state={state}: {reason}')

    def report(self,result,detail):
        scene=None if self.scene is None else self.scene[0]
        tracker=None if self.tracker is None else self.tracker[0]
        self.result_pub.publish(String(data=json.dumps(dict(session=self.session,cycle=self.cycle,
            stamp=self.ros_time(),target_id=None if self.target is None else self.target['id'],
            vision_boot=self.vision_boot,vision_epoch=None if scene is None else scene.get('epoch'),
            capture_stamp=None if scene is None else scene.get('capture_stamp'),
            target_group=(self.target if scene is None or scene.get('selected') is None else scene['selected']),
            mechanism_pose=tracker,saved_nav_goal=self.resume_goal,
            result=result,detail=str(detail)),allow_nan=False)))

    def fault(self,reason):
        if self.state=='FAULT':
            return
        if self.target is not None:
            base,camera=getattr(self,'selection_context',self.target_context())
            self.memory.remember(self.target,base,camera,self.ros_time(),'failed')
        reason=str(reason)
        result=('target_unidentifiable' if 'target_lost' in reason or 'group_ambiguous' in reason else
                'unreachable' if 'unreachable' in reason or 'configured_limits' in reason else
                'approach_timeout' if reason=='approach_timeout' else
                'communication_error' if any(word in reason for word in ('timeout','stale','disconnect')) else
                'motion_fault')
        self.report(result,reason)
        self.transition('FAULT',reason,'STOP')
        self.cancel_navigation()
        self.drive_pub.publish(Twist())

    def service(self,name,res):
        if name=='confirm_stationary':
            self.stationary_confirmed=self.mode=='stationary'
            ok=self.stationary_confirmed
        elif name=='start':
            ok=self.state=='IDLE'
            if ok:
                self.pending_start=True
        elif name=='continue':
            ok=self.state=='HOLD'
            if ok:
                # Remember the view from selection/exploration, so returning to
                # that view does not select this same group immediately.
                base,camera=self.selection_context
                self.memory.remember(self.target,base,camera,self.ros_time(),'approach_checked')
                self.report('approach_checked','operator c: return to exploration; no harvest performed')
                self.transition('RETURNING','operator_continue','RETURN')
        elif name=='clear_fault':
            ok=self.state in ('FAULT','STOPPED') and self.nav_idle() and self.base_stopped()
            if ok and self.tracker and self.tracker[0].get('fault'):
                ok=False
            if ok:
                self.target=None
                self.pending_start=False
                self.transition('IDLE','cleared; explicit start required','STOP')
        else:
            ok=True
            self.pending_start=False
            self.report('interrupted','operator stop')
            if self.state!='FAULT':
                self.transition('STOPPED','operator_stop','STOP')
            self.cancel_navigation()
            self.drive_pub.publish(Twist())
        res.success=ok
        res.message=('accepted; completion is reported on /patrol/state' if ok else
                     'rejected in current state; check stopped base, node faults and mode')
        return res

    def key(self,key):
        name={'s':'start','c':'continue',' ':'stop','r':'clear_fault'}.get(key.lower())
        if name:
            result=self.service(name,Trigger.Response())
            if not result.success:
                self.get_logger().warning(name+': '+result.message)

    def nav_idle(self):
        return self.nav_send is None and self.nav_handle is None

    def cancel_navigation(self):
        if self.nav_handle is not None and self.nav_cancel is None:
            self.navigation_event('cancel_requested')
            self.nav_cancel=self.nav_handle.cancel_goal_async()
        # If goal acceptance is pending, on_goal_response cancels it immediately.

    def send_navigation(self):
        if self.nav_client is None or not self.nav_idle() or not self.route:
            return
        if not self.nav_client.server_is_ready():
            return
        target=copy.deepcopy(self.resume_goal if self.resume_goal is not None else self.route[self.route_index])
        goal=NavigateToPose.Goal()
        goal.pose.header.frame_id=self.nc['frame_id']
        goal.pose.header.stamp=self.get_clock().now().to_msg()
        goal.pose.pose.position.x=float(target['x'])
        goal.pose.pose.position.y=float(target['y'])
        goal.pose.pose.orientation.z=math.sin(float(target['yaw'])/2)
        goal.pose.pose.orientation.w=math.cos(float(target['yaw'])/2)
        self.resume_goal=target
        self.nav_token+=1
        token=self.nav_token
        self.nav_sent_at=self.nav_feedback_at=time.monotonic()
        self.navigation_event('goal_sent')
        self.nav_send=self.nav_client.send_goal_async(goal,feedback_callback=self.on_nav_feedback)
        self.nav_send.add_done_callback(lambda future:self.on_goal_response(future,token))

    def on_nav_feedback(self,msg):
        self.nav_feedback_at=time.monotonic()

    def navigation_event(self,event,**fields):
        publisher=getattr(self,'navigation_event_pub',None)
        if publisher is None:
            return
        payload=dict(event=event,stamp=self.ros_time(),session=self.session,cycle=self.cycle,
            route_index=self.route_index,token=self.nav_token,goal=self.resume_goal,**fields)
        publisher.publish(String(data=json.dumps(payload,allow_nan=False)))
        self.get_logger().info('Navigation '+json.dumps(payload,ensure_ascii=False))

    def on_goal_response(self,future,token):
        if token!=self.nav_token:
            return
        self.nav_send=None
        try:
            handle=future.result()
            self.navigation_event('goal_response',accepted=handle.accepted)
            if not handle.accepted:
                self.fault('navigation_goal_rejected')
                return
            self.nav_handle=handle
            handle.get_result_async().add_done_callback(lambda f:self.on_nav_result(f,token))
            if self.state!='PATROL':
                self.cancel_navigation()
        except Exception as exc:
            self.fault('navigation_goal_error: '+str(exc))

    def on_nav_result(self,future,token):
        if token!=self.nav_token:
            return
        self.nav_handle=None
        self.nav_cancel=None
        try:
            status=future.result().status
            self.navigation_event('goal_result',status=status)
        except Exception as exc:
            self.fault('navigation_result_error: '+str(exc))
            return
        if self.state=='PATROL':
            if status==GoalStatus.STATUS_SUCCEEDED:
                # The only place that advances the route. Cancellation for an
                # approach, or even a late success after interruption, preserves
                # the saved target and index for reissuing after return.
                self.resume_goal=None
                self.route_index=(self.route_index+1)%len(self.route)
            else:
                self.fault('navigation_aborted_or_external_cancel: '+str(status))

    def expected_tracker(self,mode=None):
        if not self.fresh(self.tracker):
            return False
        t=self.tracker[0]
        return (t['session']==self.session and t['cycle']==self.cycle and t['request']==self.request_id
            and (mode is None or t['mode']==mode))

    def locked_observation(self):
        if not self.fresh(self.scene) or self.target is None:
            return None
        s=self.scene[0]
        if (s.get('session')!=self.session or s.get('cycle')!=self.cycle or s.get('request')!=self.request_id
                or s.get('selected_id')!=self.target['id'] or not s.get('valid')
                or not self.valid_stamp(s['capture_stamp'],self.cfg['selection']['observation_max_age_sec'])):
            return None
        return s

    def tick(self):
        now=time.monotonic()
        if self.previous_tick is not None:
            self.timer_periods.append(now-self.previous_tick)
            self.timer_periods=self.timer_periods[-600:]
        self.previous_tick=now
        if self.terminal is not None and select.select([sys.stdin],[],[],0)[0]:
            self.key(sys.stdin.read(1))
        try:
            self.step(now)
        except Exception as exc:
            self.fault('supervisor_exception: '+str(exc))
        if self.tracker_boot and self.vision_boot:
            self.publish_command()
        permitted=(self.state=='PATROL' and self.mode=='navigation' and self.fresh(self.tracker)
            and self.nav_handle is not None and self.nav_send is None
            and self.tracker[0].get('stopped') and self.tracker[0].get('exploration_ready')
            and self.odom is not None and now-self.odom[1]<self.nc['odom_timeout_sec'])
        drive=(self.last_cmd[0] if permitted and self.last_cmd is not None
               and now-self.last_cmd[1]<self.nc['velocity_timeout_sec'] else Twist())
        self.drive_pub.publish(drive)
        status=dict(stamp=self.ros_time(),session=self.session,cycle=self.cycle,request=self.request_id,
            state=self.state,reason=self.reason,mode=self.mode,command_mode=self.request_mode,
            target_id=None if self.target is None else self.target['id'],
            route_index=self.route_index,route_length=len(self.route),resume_goal=self.resume_goal,
            navigation_idle=self.nav_idle(),base_stopped=self.base_stopped(),
            base_stop_source='operator_stationary_assumption' if self.mode=='stationary' and not self.sim
                else 'simulation_stationary' if self.mode=='stationary' else 'fresh_wheel_odometry',
            mobility_permitted=permitted,
            tracker=None if self.tracker is None else self.tracker[0],
            observation=None if self.scene is None else {k:self.scene[0].get(k) for k in
                ('association_reason','selected_id','pixel_error','depth_m','desired_distance_m','valid')},
            period_sec=None if not self.timer_periods else self.timer_periods[-1])
        self.state_pub.publish(String(data=json.dumps(status,allow_nan=False)))

    def publish_command(self):
        self.command_pub.publish(String(data=json.dumps(dict(session=self.session,cycle=self.cycle,
            request=self.request_id,stamp=self.ros_time(),tracker_boot=self.tracker_boot,
            vision_boot=self.vision_boot,mode=self.request_mode,
            target_id=None if self.target is None else self.target['id']),allow_nan=False)))

    def step(self,now):
        if self.pending_start and self.state=='IDLE':
            if (self.fresh(self.tracker) and self.fresh(self.scene) and self.valid_stamp(
                    self.scene[0]['capture_stamp'],self.cfg['selection']['observation_max_age_sec'])):
                self.pending_start=False
                self.target=None
                self.transition('WAIT_BASE_STOP','waiting for base stop before initialization','STOP')
            return
        if self.state=='IDLE':
            return
        # Detect a second speed owner instead of fighting its commands.
        owners=self.get_publishers_info_by_topic(self.nc['output_velocity_topic'])
        if len(owners)>1:
            self.fault('competing_cmd_vel_cr_publisher')
        if not self.fresh(self.tracker):
            self.fault('tracker_state_stale')
        elif self.tracker[0].get('fault'):
            self.fault('tracker_fault: '+self.tracker[0]['fault'])
        if self.state in ('STOPPED','FAULT'):
            self.cancel_navigation()
            return
        if self.state in ('PATROL','APPROACH','SETTLING','HOLD','RETURNING') and not self.valid_stamp(
                self.tracker[0].get('measurement_stamp'),self.pc['status_timeout_sec']):
            self.fault('motor_measurement_stale')
            return
        if not self.fresh(self.scene) or not self.valid_stamp(self.scene[0]['capture_stamp'],self.pc['camera_timeout_sec']):
            self.fault('camera_scene_stale')
            return
        if self.mode=='navigation' and self.state not in ('WAIT_BASE_STOP',) and (
                self.odom is None or now-self.odom[1]>self.nc['odom_timeout_sec']):
            self.fault('wheel_odometry_stale')
            return
        if self.mode=='navigation' and self.state in ('INITIALIZING','RETURNING','WAIT_ROUTE','HOLD') and not self.base_stopped():
            self.fault('base_moved_during_owned_mechanism_motion')
            return
        if self.state=='WAIT_BASE_STOP':
            if self.base_stopped() and self.nav_idle():
                self.transition('INITIALIZING','base stopped; initialize origins and exploration posture','RETURN')
            elif now-self.started>self.nc['stop_timeout_sec']:
                self.fault('base_stop_or_stationary_confirmation_timeout')
        elif self.state in ('INITIALIZING','RETURNING'):
            if self.expected_tracker('RETURN') and self.tracker[0]['arrived'] and self.tracker[0]['stopped']:
                self.target=None
                self.transition('PATROL' if self.mode=='stationary' or self.route else 'WAIT_ROUTE',
                    'exploration pose measured; saved patrol goal will resume','EXPLORE')
            elif now-self.started>self.cfg['mechanism']['initialization_timeout_sec']:
                self.fault('exploration_motion_timeout')
        elif self.state=='WAIT_ROUTE':
            if self.route:
                self.transition('PATROL','patrol route available','EXPLORE')
        elif self.state=='PATROL':
            if not self.expected_tracker('EXPLORE'):
                return
            if not self.tracker[0].get('exploration_ready'):
                if now-self.started>self.pc['settle_timeout_sec']:
                    self.fault('exploration_posture_drift')
                return
            if self.mode=='navigation':
                self.send_navigation()
                if self.nav_send is not None and now-self.nav_sent_at>self.nc['goal_response_timeout_sec']:
                    self.fault('navigation_goal_response_timeout')
                    return
                if self.nav_handle is not None and now-self.nav_feedback_at>self.nc['feedback_timeout_sec']:
                    self.fault('navigation_feedback_timeout')
                    return
                if self.nav_idle() and now-self.started>self.nc['server_wait_timeout_sec']:
                    self.fault('navigation_action_server_unavailable')
                    return
            if now-self.last_selection>=1./self.cfg['selection']['rate_hz']:
                self.last_selection=now
                s=self.scene[0]
                if not self.valid_stamp(s['capture_stamp'],self.cfg['selection']['observation_max_age_sec']):
                    return
                base,camera=self.target_context()
                target=choose_group(s['groups'],self.cfg['selection'],s['target_pixel'],s['width'],s['height'],
                    self.ros_time(),self.memory,base,camera)
                if target is not None:
                    self.target=target
                    self.selection_context=(base,camera)
                    self.cycle+=1
                    self.last_target_seen=now
                    self.arrival.since=None
                    self.transition('STOPPING_BASE','candidate locked; cancel saved Nav2 goal','EXPLORE')
                    self.cancel_navigation()
        elif self.state=='STOPPING_BASE':
            self.cancel_navigation()
            observation=self.locked_observation()
            if observation is not None:
                self.last_target_seen=now
            if now-self.last_target_seen>self.cfg['selection']['lost_timeout_sec']:
                self.fault('target_lost_during_base_stop')
            elif (self.nav_idle() and self.base_stopped() and observation is not None
                    and self.expected_tracker('EXPLORE') and self.tracker[0]['stopped']):
                self.transition('APPROACH','Nav2 terminal and base measured stopped','APPROACH')
            elif now-self.started>self.nc['stop_timeout_sec']:
                self.fault('navigation_cancel_or_measured_stop_timeout')
        elif self.state in ('APPROACH','SETTLING'):
            if not self.base_stopped():
                self.fault('base_moved_during_approach')
                return
            s=self.locked_observation()
            if s is not None:
                self.last_target_seen=now
            elif now-self.last_target_seen>self.cfg['selection']['lost_timeout_sec']:
                self.fault('target_lost_or_group_ambiguous')
                return
            if s and s.get('approach_fault'):
                self.fault('vision_approach_fault: '+s['approach_fault'])
                return
            if self.tracker[0].get('ik_status')=='unreachable':
                self.fault('unreachable_arm_or_stage_goal')
                return
            if self.state=='APPROACH':
                if now-self.started>self.pc['approach_timeout_sec']:
                    self.fault('approach_timeout')
                elif s and self.arrival.update(s,now):
                    self.completion_snapshot=copy.deepcopy(s)
                    self.transition('SETTLING','within arrival tolerance; hold and measure stop','HOLD')
            else:
                if s and not self.arrival.update(s,now,relaxed=True):
                    # update() needs a dwell; only restart for a true threshold
                    # violation rather than its initial dwell return value.
                    if self.arrival.since is None:
                        self.transition('APPROACH','target left exit tolerance before completion','APPROACH')
                elif (s and self.expected_tracker('HOLD') and self.tracker[0]['stopped']
                      and self.tracker[0].get('yaw') is not None and abs(math.remainder(
                        self.tracker[0]['yaw']-math.radians(sum(self.cfg['mechanism']['exploration_joints_deg'])),
                        2*math.pi))<=self.cfg['arrival']['yaw_rad']):
                    self.report('approach_complete','held with measured stop; awaiting c')
                    self.transition('HOLD','approach_complete; c returns to saved patrol goal','HOLD')
                if self.state=='SETTLING' and now-self.started>self.pc['settle_timeout_sec']:
                    self.fault('mechanism_failed_to_settle')
        elif self.state=='HOLD':
            if not self.base_stopped():
                self.fault('base_moved_during_hold')

    def destroy_node(self):
        if self.terminal is not None:
            termios.tcsetattr(sys.stdin,termios.TCSADRAIN,self.terminal)
        if rclpy.ok():
            self.request_mode='STOP'
            self.request_id+=1
            try:
                if self.tracker_boot and self.vision_boot:
                    self.publish_command()
                self.drive_pub.publish(Twist())
            except _rclpy.RCLError:
                if rclpy.ok():
                    raise
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node=None
    try:
        node=PatrolSupervisor()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
