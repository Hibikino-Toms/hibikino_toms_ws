"""Nonblocking Nav2 patrol -> visual group approach -> hold -> same Nav2 goal.

Owns the cmd_vel -> cmd_vel_cr gate. It never accesses motor ports or runs
inference. All requests carry a boot session, cycle and monotonic request ID.
"""
import copy
from collections import deque
import json
import math
import select
import sys
import termios
import time
import tty
import uuid

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
import yaml

from .patrol_core import (
    ArrivalGate, StopApproachLimit, TargetMemory, choose_group, match_scout_position, nearby_ripe_fruit,
    ripe_fruit_in_d405_roi, scout_within_distance,
)
from .patrol_settings import validate
from .patrol_recovery import recovery_kind
from .straight_patrol import (
    DEFAULT_DISTANCE_M, DEFAULT_MIN_FORWARD_COMMAND_M_S, DEFAULT_MIN_REVERSE_COMMAND_M_S,
    DEFAULT_SPEED_M_S, DEFAULT_START_DIRECTION, StraightPatrol, parse_start_direction,
)


class PatrolSupervisor(Node):
    straight = None

    def __init__(self):
        super().__init__('patrol_supervisor')
        self.declare_parameter('config_file','')
        self.declare_parameter('mode','stationary')
        self.declare_parameter('backend','sim')
        self.declare_parameter('keyboard',True)
        self.declare_parameter('auto_start',False)
        self.declare_parameter('prepare_on_launch',False)
        self.declare_parameter('stationary_confirmed_on_launch',False)
        self.declare_parameter('straight_patrol',False)
        self.declare_parameter('straight_distance_m',DEFAULT_DISTANCE_M)
        self.declare_parameter('straight_speed_m_s',DEFAULT_SPEED_M_S)
        self.declare_parameter('hook_observation_enabled',False)
        self.declare_parameter('d435_scout_enabled',False)
        with open(self.get_parameter('config_file').value,encoding='utf-8') as stream:
            self.cfg=validate(yaml.safe_load(stream))
        self.mode=self.get_parameter('mode').value
        if self.mode not in ('stationary','navigation'):
            raise ValueError('mode must be stationary or navigation')
        self.sim=self.get_parameter('backend').value=='sim'
        self.nc=self.cfg['navigation']
        if self.get_parameter('straight_patrol').value:
            if self.mode!='navigation' or self.get_parameter('auto_start').value:
                raise ValueError('straight patrol requires navigation mode and an explicit start')
            straight_settings=self.nc.get('straight_patrol', {})
            direction=self.declare_parameter('straight_start_direction',parse_start_direction(
                straight_settings.get('start_direction',DEFAULT_START_DIRECTION))).value
            self.straight=StraightPatrol(
                self.get_parameter('straight_distance_m').value,
                self.get_parameter('straight_speed_m_s').value,
                start_direction=direction,
                odom_timeout=self.nc['odom_timeout_sec'],
                stop_confirm=self.nc['stop_confirm_sec'],
                stop_timeout=self.nc['stop_timeout_sec'],
                min_forward_command_m_s=straight_settings.get(
                    'min_forward_command_m_s', DEFAULT_MIN_FORWARD_COMMAND_M_S),
                min_reverse_command_m_s=straight_settings.get(
                    'min_reverse_command_m_s', DEFAULT_MIN_REVERSE_COMMAND_M_S))
            self.get_logger().info(
                f"Straight patrol first leg: {'forward' if self.straight.forward else 'reverse'}")
        self.pc=self.cfg['patrol']
        self.scout_cfg=self.cfg.get('scout_camera',{})
        self.scout_enabled=(bool(self.get_parameter('d435_scout_enabled').value)
            and bool(self.scout_cfg.get('enabled',False)))
        self.rc=self.cfg['recovery']
        self.recovery=None
        self.recovery_attempts={}
        self.unreachable_since=None
        self.hook_enabled=self.get_parameter('hook_observation_enabled').value
        self.hook=None
        self.hook_boot=None
        self.hook_view_index=0
        self.hook_view=None
        self.hook_started_stamp=0.
        self.hook_reference=None
        self.hook_confirmed=None
        self.session=uuid.uuid4().hex
        self.cycle=0
        self.request_id=0
        self.state='IDLE'
        self.reason='start_required'
        self.started=time.monotonic()
        self.exploration_not_ready_since=None
        self.exploration_ready_since=None
        self.settle_outside_since=None
        self.exploration_correction_attempts=0
        self.request_mode='STOP'
        self.tracker=None
        self.scene=None
        self.scout_scene=None
        self.tracker_boot=self.vision_boot=self.scout_boot=None
        self.odom=None
        self.odom_history=deque(maxlen=300)
        self.odom_still_since=None
        prepare=bool(self.get_parameter('prepare_on_launch').value)
        assume_fixed=bool(self.get_parameter('stationary_confirmed_on_launch').value)
        if assume_fixed and (not prepare or self.mode!='stationary'):
            raise ValueError('stationary_confirmed_on_launch requires stationary preparation')
        self.stationary_confirmed=self.mode=='stationary' and (self.sim or assume_fixed)
        self.preparation_tf=None
        if prepare and not self.sim and self.mode=='navigation' and not self.straight:
            self.preparation_tf=Buffer()
            self.preparation_tf_listener=TransformListener(self.preparation_tf,self)
        self.route=[] if self.straight else copy.deepcopy(self.nc['waypoints'])
        self.route_index=0
        self.nav_client=(ActionClient(self,NavigateToPose,self.nc['action_name'])
                         if self.mode=='navigation' and not self.straight else None)
        self.nav_handle=None
        self.nav_send=None
        self.nav_cancel=None
        self.nav_token=0
        self.nav_sent_at=None
        self.nav_feedback_at=None
        self.resume_goal=None
        self.last_cmd=None
        self.target=None
        self.target_source='none'
        self.retarget_reference_m=None
        self.retarget_used_ids=set()
        self.retarget_count=0
        self.scout_target_world=None
        self.scout_target_map=None
        self.scout_target_id=None
        self.scout_camera_name=None
        self.d405_z_search_phase=None
        self.d405_z_search_started=None
        # The launch validates that recognition and the exploration pose use
        # the same configured tracking yaw.
        self.approach_yaw_rad=math.radians(sum(self.cfg['mechanism']['exploration_joints_deg']))
        self.target_selected_at=None
        self.last_target_seen=None
        self.memory=TargetMemory(self.cfg['memory'])
        self.arrival=ArrivalGate(self.cfg['arrival'])
        stop_limit=self.cfg['selection'].get('stop_approach_limit')
        self.stop_approach_limit=StopApproachLimit(stop_limit) if stop_limit is not None else None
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
        self.scout_scene_sub=self.create_subscription(String,'/patrol/scout_scene',self.scout_scene_callback,1)
        self.odom_sub=self.create_subscription(Odometry,self.nc['odom_topic'],self.odom_callback,qos_profile_sensor_data)
        if self.straight:
            self.imu_sub=self.create_subscription(Imu,'/livox/imu',
                lambda msg:self.straight.observe_imu(msg,time.monotonic()),qos_profile_sensor_data)
        else:
            self.vel_sub=self.create_subscription(Twist,self.nc['input_velocity_topic'],self.velocity_callback,1)
            self.waypoint_sub=self.create_subscription(PoseStamped,'/rviz_goal_pose',self.waypoint_callback,10)
        self.key_sub=self.create_subscription(String,'/patrol/key',lambda m:self.key(m.data),1)
        self.hook_sub=self.create_subscription(String,'/patrol/hook_state',self.hook_callback,1)
        self.service_handles=[self.create_service(Trigger,'/patrol/'+name,
            lambda req,res,name=name:self.service(name,res)) for name in
            ('start','stop','continue','clear_fault','confirm_stationary','observe_hook','return_without_aim')]
        self.terminal=None
        if self.get_parameter('keyboard').value and sys.stdin.isatty():
            self.terminal=termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
        self.timer=self.create_timer(1./self.pc['control_rate_hz'],self.tick)
        self.pending_start=bool(self.get_parameter('auto_start').value)
        self.pending_prepare=prepare and not self.pending_start
        self.preparing_initialization=False
        self.get_logger().info('s=start; h=observe clicked fruit; c=return after aim confirmation '
            '(or approach hold when hook disabled); b=return after no aim; Space=stop; r=clear to idle. '
            'Use /patrol/key or Trigger services when launch stdin is unavailable. '
            'Interrupted patrol resumes the saved travel leg.')

    def ros_time(self):
        return self.get_clock().now().nanoseconds/1e9

    def hook_callback(self,msg):
        try:
            d=json.loads(msg.data)
            if (not self.valid_stamp(d['stamp'],.6) or d.get('session')!=self.session
                    or d.get('cycle')!=self.cycle or d.get('request')!=self.request_id):
                return
            if self.state.startswith('HOOK_') and self.hook_boot and d['observer_boot']!=self.hook_boot:
                self.fault('hook_observer_restarted')
                return
            if self.hook and d['stamp']<=self.hook[0]['stamp']:
                return
            self.hook=(d,time.monotonic())
        except (ValueError,KeyError,TypeError):
            return

    def hook_fresh(self):
        return (self.hook is not None and time.monotonic()-self.hook[1]<.6
                and self.valid_stamp(self.hook[0]['stamp'],.6)
                and self.hook[0]['request']==self.request_id)

    def hook_capture(self):
        self.hook_started_stamp=self.ros_time()
        self.transition('HOOK_OBSERVING','capture five seconds after measured stop','HOLD')

    def next_hook_view(self,reason):
        self.report('hook_view_not_confirmed',reason)
        self.hook_view_index+=1
        hc=self.cfg['hook_observation']
        if self.hook_view_index>=len(hc['angles_deg']) or self.hook_reference is None:
            self.transition('HOOK_FAILED','no consistent aim; b returns without confirmation','HOLD')
            return
        self.hook_view=dict(self.hook_reference,angle_deg=hc['angles_deg'][self.hook_view_index])
        self.transition('HOOK_MOVING','preflight orbit; Y/Z held; '+str(reason),'VIEW')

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

    def scout_scene_callback(self,msg):
        if not self.scout_enabled:
            return
        try:
            d=json.loads(msg.data)
            if (d.get('source')!='d435' or not self.valid_stamp(d['stamp'],self.pc['status_timeout_sec'])
                    or not self.valid_stamp(d['capture_stamp'],self.scout_cfg['frame_timeout_sec']*1.5)):
                return
            if self.scout_boot and d['boot_id']!=self.scout_boot and self.state!='IDLE':
                self.fault('d435_scout_restarted')
                return
            if self.scout_scene and d['stamp']<=self.scout_scene[0]['stamp']:
                return
            self.scout_boot=d['boot_id']
            self.scout_scene=(d,time.monotonic())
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
        linear_speed=math.sqrt(t.linear.x**2+t.linear.y**2+t.linear.z**2)
        angular_speed=max(abs(t.angular.x),abs(t.angular.y),abs(t.angular.z))
        stopped=(linear_speed<=self.nc['stop_linear_m_s'] and angular_speed<=self.nc['stop_angular_rad_s'])
        gap=self.odom is not None and now-self.odom[1]>self.nc['odom_timeout_sec']
        if not stopped or gap:
            self.odom_still_since=None
        elif self.odom_still_since is None:
            self.odom_still_since=now
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        sample=dict(stamp=stamp,pose=[p.x,p.y,yaw],frame=msg.header.frame_id,stopped=stopped,
                    linear_m_s=linear_speed,angular_rad_s=angular_speed,
                    longitudinal_m_s=t.linear.x,yaw_rate_rad_s=t.angular.z)
        self.odom=(sample,now)
        self.odom_history.append(sample)
        if self.straight:
            self.straight.observe_odom(sample['pose'],stopped,now)

    def odom_pose_at(self, stamp):
        """Interpolate the base pose at a camera capture timestamp."""
        if self.mode=='stationary' and self.stationary_confirmed:
            return [0.0,0.0,0.0]
        samples=list(self.odom_history)
        if not samples or not math.isfinite(float(stamp)):
            return None
        before=[sample for sample in samples if sample['stamp']<=stamp]
        after=[sample for sample in samples if sample['stamp']>=stamp]
        if before and after:
            a,b=before[-1],after[0]
            if a['frame']!=b['frame']:
                return None
            span=b['stamp']-a['stamp']
            u=0.0 if span<=1e-9 else (stamp-a['stamp'])/span
            yaw_delta=math.atan2(math.sin(b['pose'][2]-a['pose'][2]),
                                 math.cos(b['pose'][2]-a['pose'][2]))
            return [a['pose'][0]+u*(b['pose'][0]-a['pose'][0]),
                    a['pose'][1]+u*(b['pose'][1]-a['pose'][1]),
                    a['pose'][2]+u*yaw_delta]
        nearest=min(samples,key=lambda sample:abs(sample['stamp']-stamp))
        if abs(nearest['stamp']-stamp)>self.rc['pose_sync_tolerance_sec']:
            return None
        return list(nearest['pose'])

    def tracking_point_to_odom(self, point_tracking, base_pose):
        """Convert tracking axes through the arm mounting yaw into odom XYZ."""
        right,forward,up=map(float,point_tracking)
        x,y,yaw=map(float,base_pose)
        yaw+=math.radians(self.scout_cfg.get('tracking_forward_yaw_in_base_deg',0.0))
        return [x+math.cos(yaw)*forward+math.sin(yaw)*right,
                y+math.sin(yaw)*forward-math.cos(yaw)*right,
                up]

    def remember_selected_target(self, result):
        if self.target is None:
            return
        if self.scout_target_map is not None:
            self.memory.remember_metric(
                self.scout_target_map, self.scout_target_id,
                self.scout_camera_name or self.scout_cfg.get('serial_number','D435'),
                self.ros_time(), result,
            )
            return
        base,camera=getattr(self,'selection_context',self.target_context())
        self.memory.remember(self.target,base,camera,self.ros_time(),result)

    def velocity_callback(self,msg):
        vals=[msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z]
        if not all(math.isfinite(v) for v in vals):
            self.fault('nonfinite_navigation_velocity')
            return
        self.last_cmd=(msg,time.monotonic())

    def waypoint_callback(self,msg):
        if self.state not in ('IDLE','WAIT_ROUTE','PREPARING_SEARCH','READY_TO_START'):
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

    def current_base_position(self, now):
        if (self.mode != 'navigation' or self.odom is None or
                now - self.odom[1] > self.nc['odom_timeout_sec']):
            return None
        sample = self.odom[0]
        if not self.valid_stamp(sample['stamp'], self.nc['odom_timeout_sec']):
            return None
        return (sample['frame'], *sample['pose'][:2])

    def target_context(self):
        base=self.odom[0]['pose'] if self.odom is not None and time.monotonic()-self.odom[1]<self.nc['odom_timeout_sec'] else None
        if self.mode=='stationary' and self.stationary_confirmed:
            base=[0.,0.,0.]
        t=None if self.tracker is None else self.tracker[0]
        camera=None if not t or t.get('joints') is None else [*t['joints'],t['y_m'],t['z_m']]
        return base,camera

    def transition(self,state,reason,mode=None,*,keep_request=False):
        if state!='D405_ACQUIRE' or self.state!='D405_ACQUIRE':
            self.d405_z_search_phase=None
            self.d405_z_search_started=None
        self.state,self.reason,self.started=state,str(reason),time.monotonic()
        self.settle_outside_since=None
        self.exploration_not_ready_since=None
        self.exploration_ready_since=None
        if mode is not None:
            self.request_mode=mode
        if not keep_request:
            self.request_id+=1
        self.unreachable_since=None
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
        reason=str(reason)
        kind=recovery_kind(reason)
        if (self.rc['enabled'] and kind is not None and self.state not in ('IDLE','STOPPED','RECOVERY_REQUIRED')
                and self.tracker is not None and self.tracker[0].get('initialized')
                and not self.tracker[0].get('fault')):
            self.begin_recovery(reason,kind)
            return
        self.remember_selected_target('failed')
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

    def scene_fresh(self):
        return (self.fresh(self.scene) and
            self.valid_stamp(self.scene[0].get('capture_stamp'),self.pc['camera_timeout_sec']))

    def scout_scene_fresh(self):
        return (self.scout_enabled and self.fresh(self.scout_scene) and
            self.scout_scene[0].get('valid') is True and
            self.valid_stamp(self.scout_scene[0].get('capture_stamp'),
                float(self.scout_cfg['frame_timeout_sec'])*1.5))

    def uses_scout_scene(self):
        recovery_state=self.recovery['resume_state'] if self.state=='RECOVERING' and self.recovery else None
        return self.scout_enabled and (
            self.state in ('PATROL','STOPPING_BASE','COARSE_ALIGNMENT','STOPPING_FOR_POSTURE',
                           'PREPARING_SEARCH','READY_TO_START')
            or recovery_state in ('PATROL','STOPPING_BASE','COARSE_ALIGNMENT','STOPPING_FOR_POSTURE',
                                  'PREPARING_SEARCH','READY_TO_START'))

    def active_scene_fresh(self):
        return self.scout_scene_fresh() if self.uses_scout_scene() else self.scene_fresh()

    def locked_target_observation(self):
        if self.target_source=='d435':
            return self.locked_scout_observation()
        return self.locked_observation()

    def begin_recovery(self,reason,kind,resume_state=None,resume_mode=None):
        if self.state=='RECOVERING':
            return
        original=resume_state or self.state
        mode=resume_mode or self.request_mode
        if kind=='realign' or original=='SETTLING':
            original,mode='APPROACH','APPROACH'
        if original=='HOOK_CONFIRMED':
            original,mode='HOOK_OBSERVING','HOLD'
        attempt=self.recovery_attempts.get(kind,0)+1
        self.recovery_attempts[kind]=attempt
        self.recovery=dict(kind=kind,reason=str(reason),attempt=attempt,
            resume_state=original,resume_mode=mode,started=time.monotonic(),
            fresh_since=None,last_capture=None,fresh_samples=0,phase='waiting_for_measured_stop')
        self.hook_confirmed=None
        self.transition('RECOVERING',str(reason)+'; hold, recheck and recover','HOLD')
        self.cancel_navigation()
        self.drive_pub.publish(Twist())
        self.navigation_event('recovery_requested',kind=kind,reason=str(reason),attempt=attempt)
        if attempt>self.rc['max_attempts']:
            self.recovery_required('recovery_attempts_exhausted: '+kind)

    def recovery_required(self,reason):
        self.report('recovery_required',reason)
        self.transition('RECOVERY_REQUIRED',reason+'; r clears, s explicitly restarts','HOLD')
        self.cancel_navigation()
        self.drive_pub.publish(Twist())

    def abandon_target(self,reason):
        self.remember_selected_target('failed')
        self.report('target_skipped',reason)
        self.target=None
        self.completion_snapshot=None
        self.arrival.since=None
        self.recovery=None
        self.transition('RETURNING',reason+'; return and resume saved patrol goal','RETURN')

    def try_retarget_d405(self, recovery, now):
        """Ask for a new fruit lock while the stopped approach is in HOLD."""
        selection = self.cfg['selection']
        setting = selection.get('d405_retarget') or {}
        if (not setting.get('enabled') or self.target_source != 'd405' or
                recovery['kind'] != 'target' or recovery['resume_state'] != 'APPROACH' or
                self.retarget_count >= setting['max_switches'] or not self.scene_fresh()):
            return False
        fence = recovery.setdefault('retarget_after_stamp', self.tracker[0]['measurement_stamp'])
        scene = self.scene[0]
        stamp = scene['capture_stamp']
        previous_stamp = recovery.get('retarget_sample_stamp', fence)
        if ((scene.get('session'), scene.get('cycle'), scene.get('request')) != (
                self.session, self.cycle, self.request_id) or stamp <= fence or
                not self.valid_stamp(stamp, selection['observation_max_age_sec']) or
                stamp <= previous_stamp):
            return False
        if stamp - previous_stamp > selection['observation_max_age_sec']:
            recovery.pop('retarget_candidate', None)
        recovery['retarget_sample_stamp'] = stamp
        active_fruit = self.target.get('target_fruit_id')
        active_ids = {active_fruit} if active_fruit is not None else set(self.target['members'])
        reference = self.retarget_reference_m
        if reference is None:
            reference = self.target.get('center_tracking_m')
        replacement = nearby_ripe_fruit(scene, selection, reference,
                                       self.retarget_used_ids | active_ids, setting['radius_m'])
        if replacement is None:
            recovery.pop('retarget_candidate', None)
            return False
        target, distance = replacement
        fruit_id = target['target_fruit_id']
        previous_id, count = recovery.get('retarget_candidate', (None, 0))
        count = count + 1 if previous_id == fruit_id else 1
        recovery['retarget_candidate'] = (fruit_id, count)
        if now - recovery['started'] < setting['after_hold_sec'] or count < self.rc['fresh_samples']:
            return False
        group_id = self.target['id']
        self.retarget_reference_m = reference
        self.retarget_used_ids.update(active_ids | {fruit_id})
        self.retarget_count += 1
        self.target = target
        self.completion_snapshot = None
        self.arrival.since = None
        recovery.update(started=now, fresh_since=None, fresh_samples=0, last_capture=None,
                        phase='waiting_for_measured_stop')
        for key in ('retarget_after_stamp', 'retarget_sample_stamp', 'retarget_candidate'):
            recovery.pop(key, None)
        self.navigation_event('d405_ripe_fruit_retarget', previous_group_id=group_id,
                              group_id=target['id'], fruit_id=fruit_id, distance_m=distance,
                              switch_count=self.retarget_count)
        self.transition('RECOVERING', f'D405 target lost; confirm alternative ripe fruit {fruit_id}', 'HOLD')
        return True

    def step_recovery(self,now):
        self.cancel_navigation()
        r=self.recovery
        if r is None:
            self.recovery_required('missing_recovery_context')
            return
        elapsed=now-r['started']
        if elapsed>=self.rc['wait_timeout_sec']:
            self.recovery_required('recovery_wait_timeout: '+r['reason'])
            return
        measured=(self.expected_tracker('HOLD') and self.tracker[0].get('stopped')
            and self.valid_stamp(self.tracker[0].get('measurement_stamp'),self.pc['status_timeout_sec'])
            and self.base_stopped() and self.nav_idle())
        if not measured:
            r['fresh_since']=None
            r['fresh_samples']=0
            r['phase']='waiting_for_measured_stop'
            for key in ('retarget_after_stamp', 'retarget_sample_stamp', 'retarget_candidate'):
                r.pop(key, None)
            if (elapsed>self.nc['stop_timeout_sec'] and not self.base_stopped() and
                    self.odom is not None and now-self.odom[1]<=self.nc['odom_timeout_sec']):
                self.fault('base_failed_to_stop_during_recovery')
            return
        r['phase']='waiting_for_fresh_observation'
        if r['kind']=='abandon_target':
            self.abandon_target(r['reason'])
            return
        # Try the original lock first. A new fruit requires its own stopped handover.
        needs_target=self.target is not None and r['resume_state'] in (
            'STOPPING_BASE','COARSE_ALIGNMENT','APPROACH','SETTLING','HOLD')
        locked=self.locked_target_observation() if needs_target else True
        if needs_target and locked is None and self.try_retarget_d405(r, now):
            return
        if locked is not None:
            for key in ('retarget_after_stamp', 'retarget_sample_stamp', 'retarget_candidate'):
                r.pop(key, None)
        if needs_target and locked is None and elapsed>=self.rc['target_reacquire_sec']:
            self.abandon_target('target_not_reidentified: '+r['reason'])
            return
        ready=(self.active_scene_fresh() and locked is not None and elapsed>=self.rc['retry_delay_sec'])
        if r['kind']=='navigation':
            ready=ready and self.nav_client is not None and self.nav_client.server_is_ready()
        if r['resume_state'].startswith('HOOK_'):
            ready=ready and self.hook_fresh()
        if not ready:
            r['fresh_since']=None
            r['fresh_samples']=0
            return
        active_sample=self.scout_scene if self.uses_scout_scene() else self.scene
        capture=active_sample[0]['capture_stamp']
        if r['fresh_since'] is None:
            r['fresh_since']=now
        if capture!=r['last_capture']:
            r['last_capture']=capture
            r['fresh_samples']+=1
        if now-r['fresh_since']<self.rc['stable_sec'] or r['fresh_samples']<self.rc['fresh_samples']:
            return
        state,mode=r['resume_state'],r['resume_mode']
        if self.straight and r['kind']=='straight_travel':
            self.straight.clear_fault()
        self.navigation_event('recovery_complete',kind=r['kind'],attempt=r['attempt'])
        self.recovery=None
        self.last_target_seen=now
        self.arrival.since=None
        if state=='HOOK_OBSERVING':
            self.hook_capture()  # Restart acquisition; never reuse an old confirmed aim.
        else:
            self.transition(state,'fresh observations and measured stop; resume '+state,mode)

    def finish_return(self, arm_ready):
        return True

    def service(self,name,res):
        if name=='confirm_stationary':
            self.stationary_confirmed=self.mode=='stationary'
            ok=self.stationary_confirmed
        elif name=='start':
            if self.state in ('PREPARING_SEARCH','READY_TO_START'):
                blockers=self.preparation_blockers()
                res.success=not blockers and self.state=='READY_TO_START'
                if res.success:
                    # EXPLORE is already held and both measurements and the
                    # scene belong to this request. Keep the settled command.
                    self.last_selection=-math.inf
                    if self.mode=='stationary' and self.stop_approach_limit is not None:
                        self.stop_approach_limit.reset()
                    self.transition('PATROL','operator start; begin prepared search',keep_request=True)
                    res.message='exploration started'
                else:
                    res.message='startup preparation: '+(', '.join(blockers) or 'waiting for READY_TO_START')
                return res
            ok=self.state=='IDLE' and not self.pending_prepare
            if ok:
                if self.mode=='stationary' and self.stop_approach_limit is not None:
                    self.stop_approach_limit.reset()
                self.pending_start=True
                self.exploration_correction_attempts=0
                self.recovery_attempts={}
                self.recovery=None
        elif name=='observe_hook':
            ok=(self.hook_enabled and self.state=='HOLD' and self.expected_tracker('HOLD')
                and self.tracker[0]['stopped'] and self.base_stopped() and self.nav_idle()
                and self.hook_fresh() and self.hook[0].get('selected_fruit_id') is not None
                and self.hook[0].get('front_camera') is not None)
            if ok:
                d=self.hook[0]
                self.hook_boot=d['observer_boot']
                self.hook_reference=dict(centre_m=d['centre_m'],front_camera=d['front_camera'])
                self.hook_view_index=0
                self.hook_confirmed=None
                self.hook_capture()
        elif name in ('continue','return_without_aim'):
            ok=(self.state=='HOOK_FAILED' if name=='return_without_aim' else
                self.state==('HOOK_CONFIRMED' if self.hook_enabled else 'HOLD'))
            if ok:
                # Remember the view from selection/exploration, so returning to
                # that view does not select this same group immediately.
                self.remember_selected_target(
                    'failed' if self.state=='HOOK_FAILED' else 'approach_checked'
                )
                self.report('hook_aim_unconfirmed' if self.state=='HOOK_FAILED' else 'approach_checked',
                    'return to exploration; no harvest performed; '+json.dumps(self.hook_confirmed))
                self.transition('RETURNING','operator_continue','RETURN')
        elif name=='clear_fault':
            ok=self.state in ('FAULT','STOPPED','RECOVERY_REQUIRED') and self.nav_idle() and self.base_stopped()
            if ok and self.tracker and self.tracker[0].get('fault'):
                ok=False
            if ok:
                self.target=None
                self.pending_start=False
                self.pending_prepare=False
                self.preparing_initialization=False
                self.recovery=None
                if self.straight:
                    self.straight.clear_fault()
                self.transition('IDLE','cleared; explicit start required','STOP')
        else:
            ok=True
            self.pending_start=False
            self.pending_prepare=False
            self.preparing_initialization=False
            self.recovery=None
            self.report('interrupted','operator stop')
            if self.state!='FAULT':
                self.transition('STOPPED','operator_stop','STOP')
            self.cancel_navigation()
            self.drive_pub.publish(Twist())
        res.success=ok
        res.message=('accepted; completion is reported on /patrol/state' if ok else
                     'rejected in current state; check stopped base, node faults and mode')
        if not ok and name=='start' and (
                self.pending_prepare or self.preparing_initialization and self.state in ('WAIT_BASE_STOP','INITIALIZING')):
            res.message='startup preparation in progress; wait for READY_TO_START'
        if not ok and name=='observe_hook':
            res.message='h needs HOLD, a clicked fruit in the approached truss, fresh RGB-D/TF and measured stop; check /patrol/hook_state and /harvest_hook/diagnostics'
        return res

    def key(self,key):
        name={'s':'start','c':'continue','h':'observe_hook','b':'return_without_aim',' ':'stop','r':'clear_fault'}.get(key.lower())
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
            elif status==GoalStatus.STATUS_CANCELED:
                self.pending_start=False
                self.recovery=None
                self.report('interrupted','external_navigation_cancel')
                self.transition('STOPPED','external_navigation_cancel; explicit restart required','STOP')
                self.drive_pub.publish(Twist())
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
        fruit_id = self.target.get('target_fruit_id')
        if fruit_id is not None and (s.get('selected') or {}).get('anchor_ids') != [fruit_id]:
            return None
        return s

    def locked_scout_observation(self):
        if not self.scout_scene_fresh() or self.target is None:
            return None
        s=self.scout_scene[0]
        if (s.get('session')!=self.session or s.get('cycle')!=self.cycle
                or s.get('request')!=self.request_id
                or not s.get('valid')
                or not self.valid_stamp(s['capture_stamp'],self.scout_cfg['frame_timeout_sec']*1.5)):
            return None
        selected=s.get('selected')
        if (s.get('selected_id')==self.target['id'] and isinstance(selected,dict)
                and selected.get('center_tracking_m') is not None):
            return s if scout_within_distance(selected,self.cfg['selection']) else None
        # During braking, motion/occlusion can replace the image ID. Compare
        # fresh 3-D groups at the measured stopped base before changing the lock.
        if self.scout_target_map is None or not self.base_stopped() or not self.nav_idle():
            return None
        stamp=s['capture_stamp']
        if not self.valid_stamp(stamp,self.cfg['selection']['observation_max_age_sec']):
            return None
        base=self.odom_pose_at(stamp)
        if base is None:
            return None
        groups=[]
        for group in s['groups']:
            point=group.get('center_tracking_m')
            if (point is None or not np.isfinite(point).all()
                    or group.get('edge_clipped') or group.get('merged')
                    or self.cfg['selection']['require_ripe'] and group.get('ripe_fraction',0)<=0):
                continue
            groups.append((group,self.tracking_point_to_odom(point,base)))
        match=match_scout_position(groups,self.scout_target_map,
                                   min(.07,self.cfg['memory']['metric_position_radius_m']),.02)
        if match is None:
            return None
        group,point=match
        if not scout_within_distance(group,self.cfg['selection']):
            return None
        return dict(s,selected=group,selected_id=group['id'],reassociated_scout_point=point)

    def tick(self):
        now=time.monotonic()
        if self.previous_tick is not None:
            self.timer_periods.append(now-self.previous_tick)
            self.timer_periods=self.timer_periods[-600:]
        self.previous_tick=now
        if self.terminal is not None and select.select([sys.stdin],[],[],0)[0]:
            self.key(sys.stdin.read(1))
        try:
            if self.straight and self.state not in (
                    'IDLE','STOPPED','FAULT','WAIT_BASE_STOP','RECOVERING','RECOVERY_REQUIRED'):
                if self.straight.fault_reason:
                    self.fault(self.straight.fault_reason)
                elif not self.straight.odom_fresh(now) or not self.valid_stamp(
                        self.odom[0]['stamp'],self.nc['odom_timeout_sec']):
                    self.fault('straight_odom_stale')
            self.step(now)
        except Exception as exc:
            self.fault('supervisor_exception: '+str(exc))
        if self.tracker_boot and self.vision_boot:
            self.publish_command()
        permitted=(self.state=='PATROL' and self.mode=='navigation' and self.fresh(self.tracker)
            and self.tracker[0].get('stopped') and self.tracker[0].get('exploration_ready')
            and self.odom is not None and now-self.odom[1]<self.nc['odom_timeout_sec'])
        if self.straight:
            permitted=permitted and self.expected_tracker('EXPLORE')
            drive=Twist()
            drive.linear.x,drive.angular.z=self.straight.command(now,permitted)
            if permitted and self.straight.fault_reason:
                self.fault(self.straight.fault_reason)
                permitted=False
        else:
            permitted=permitted and self.nav_handle is not None and self.nav_send is None
            drive=(self.last_cmd[0] if permitted and self.last_cmd is not None
                   and now-self.last_cmd[1]<self.nc['velocity_timeout_sec'] else Twist())
        self.drive_pub.publish(drive)
        status=dict(stamp=self.ros_time(),session=self.session,cycle=self.cycle,request=self.request_id,
            state=self.state,reason=self.reason,mode=self.mode,command_mode=self.request_mode,
            start_ready=self.state=='READY_TO_START',
            preparation_blockers=(self.preparation_blockers()
                if self.state in ('PREPARING_SEARCH','READY_TO_START') else []),
            target_id=None if self.target is None else self.target['id'],
            target_fruit_id=None if self.target is None else self.target.get('target_fruit_id'),
            target_source=self.target_source,
            d405_z_search_phase=self.d405_z_search_phase,
            approach_yaw_deg=math.degrees(self.approach_yaw_rad),
            hook_enabled=self.hook_enabled,hook_view_index=self.hook_view_index,
            hook_angle_deg=(self.cfg['hook_observation']['angles_deg'][self.hook_view_index] if self.hook_enabled
                            and self.hook_view_index<len(self.cfg['hook_observation']['angles_deg']) else 0),
            hook_started_stamp=self.hook_started_stamp,hook_confirmed=self.hook_confirmed,
            hook_progress=(None if not self.hook_fresh() else
                {k:self.hook[0].get(k) for k in ('count','elapsed_sec','capture_started')}),
            target_group=(None if self.scene is None else self.scene[0].get('selected')),
            route_index=self.route_index,route_length=len(self.route),resume_goal=self.resume_goal,
            navigation_idle=self.nav_idle(),base_stopped=self.base_stopped(),
            base_stop_source='operator_stationary_assumption' if self.mode=='stationary' and not self.sim
                else 'simulation_stationary' if self.mode=='stationary' else 'fresh_wheel_odometry',
            mobility_permitted=permitted,
            exploration_not_ready_sec=(0. if self.exploration_not_ready_since is None else
                max(0.,now-self.exploration_not_ready_since)),
            exploration_correction_attempts=self.exploration_correction_attempts,
            recovery=(None if self.recovery is None else dict(
                kind=self.recovery['kind'],reason=self.recovery['reason'],phase=self.recovery['phase'],
                attempt=self.recovery['attempt'],elapsed_sec=max(0.,now-self.recovery['started']),
                fresh_samples=self.recovery['fresh_samples'],resume_state=self.recovery['resume_state'])),
            camera_fresh=self.active_scene_fresh(),
            d435_scout=(None if self.scout_scene is None else {
                'fresh':self.scout_scene_fresh(),
                'selected_id':self.scout_scene[0].get('selected_id'),
                'capture_stamp':self.scout_scene[0].get('capture_stamp'),
                'target_tracking_m':None if self.scout_scene[0].get('selected') is None else
                    self.scout_scene[0]['selected'].get('center_tracking_m')}),
            tracker=None if self.tracker is None else self.tracker[0],
            observation=None if self.scene is None else {k:self.scene[0].get(k) for k in
                ('association_reason','selected_id','pixel_error','depth_m','desired_distance_m','valid')},
            period_sec=None if not self.timer_periods else self.timer_periods[-1])
        limit = self.stop_approach_limit
        if limit is not None:
            status['stop_approach_limit'] = dict(
                attempts=limit.attempts, max_attempts=limit.max_attempts,
                waiting_for_travel=limit.waiting_for_travel,
                displacement_m=limit.displacement_m, minimum_displacement_m=limit.minimum_displacement_m,
            )
        if self.straight:
            status['straight_patrol']=dict(
                direction='forward' if self.straight.forward else 'reverse',
                position_m=self.straight.position,heading_rad=self.straight.heading,
                heading_source=self.straight.heading_source)
        self.state_pub.publish(String(data=json.dumps(status,allow_nan=False)))

    def publish_command(self):
        coarse_point=(self.scout_target_world if self.request_mode=='COARSE' and
            self.scout_target_world is not None else None)
        self.command_pub.publish(String(data=json.dumps(dict(session=self.session,cycle=self.cycle,
            request=self.request_id,stamp=self.ros_time(),tracker_boot=self.tracker_boot,
            vision_boot=self.vision_boot,mode=self.request_mode,
            target_id=None if self.target is None else self.target['id'],
            target_fruit_id=None if self.target is None else self.target.get('target_fruit_id'),
            target_source=self.target_source,scout_target_world_m=coarse_point,
            recover_y=bool(getattr(self,'y_recovery_authorized',False)),
            d405_z_search=(self.state=='D405_ACQUIRE' and self.d405_z_search_phase=='raising'),
            hook_view=self.hook_view if self.request_mode=='VIEW' else None),allow_nan=False)))

    def step_d405_acquire(self, now):
        phase = self.d405_z_search_phase
        search_window = self.scout_cfg.get('d405_acquire_window_sec', 1.0)
        elapsed = now - self.started
        if not self.base_stopped() or (phase == 'raising' and not self.nav_idle()):
            self.fault('base_moved_during_d405_acquisition')
            return
        if phase == 'raising' and (
                now - self.d405_z_search_started > self.scout_cfg['coarse_timeout_sec']):
            self.fault('D405 Z search exceeded movement budget')
            return
        if not self.expected_tracker('HOLD'):
            return
        tracker = self.tracker[0]
        if phase != 'raising' and not tracker['stopped']:
            return
        scene = self.scene[0] if self.scene_fresh() else None
        selection = dict(self.cfg['selection'])
        if scene and ((scene.get('session'), scene.get('cycle'), scene.get('request')) != (
                self.session, self.cycle, self.request_id)
                or not self.valid_stamp(scene['capture_stamp'], selection['observation_max_age_sec'])):
            scene = None
        selection['detection_min_frames'] = self.scout_cfg.get(
            'd405_acquire_min_frames', selection['detection_min_frames'])
        base, camera = self.target_context()
        target = None if scene is None else choose_group(
            scene['groups'], selection, scene['target_pixel'], scene['width'], scene['height'],
            self.ros_time(), self.memory, base, camera)
        if phase == 'raising':
            if tracker.get('arrived') and tracker['stopped']:
                self.d405_z_search_phase = 'at_limit'
                self.transition('D405_ACQUIRE', 'D405 Z search reached upper limit; check settled view', 'HOLD')
            elif target is not None:
                self.d405_z_search_phase = 'settling'
                self.transition('D405_ACQUIRE', 'D405 detected an eligible truss; stop Z and verify', 'HOLD')
            return
        if target is not None:
            self.target = target
            self.target_source = 'd405'
            self.scout_target_world = None
            self.selection_context = (base, camera)
            self.last_target_seen = now
            self.arrival.since = None
            self.transition('APPROACH', 'D405 acquired a stable ripe group; visual tracking at '
                            f'{math.degrees(self.approach_yaw_rad):.2f}deg yaw', 'APPROACH')
            return
        if (phase != 'at_limit' and elapsed >= search_window and self.scout_cfg.get('d405_z_search_enabled')
                and scene is not None and ripe_fruit_in_d405_roi(scene, selection)
                and self.nav_idle()
                and (self.d405_z_search_started is None
                     or now - self.d405_z_search_started < self.scout_cfg['coarse_timeout_sec'])):
            if self.d405_z_search_started is None:
                self.d405_z_search_started = now
            self.d405_z_search_phase = 'raising'
            self.transition('D405_ACQUIRE', 'ripe D405 fruit within ROI; raise Z to acquire the truss', 'HOLD')
            return
        if elapsed > (search_window if phase == 'at_limit' else self.scout_cfg['d405_acquire_timeout_sec']):
            detail = ('D405 acquired no eligible ripe group at the upper Z limit' if phase == 'at_limit'
                      else 'D405 did not acquire a stable ripe group after D435 coarse alignment')
            self.report('target_unidentifiable', detail)
            self.transition('RETURNING', detail + '; return to exploration and resume saved route', 'RETURN')

    def finish_initialization(self, arm_ready):
        """Allow extensions to initialize auxiliary axes before patrol starts."""
        return True

    def auxiliary_start_ready(self):
        return True

    def preparation_blockers(self):
        blockers=[]
        if not self.base_stopped() or not self.nav_idle():
            blockers.append('base_stop')
        if (not self.expected_tracker('EXPLORE') or not self.tracker[0].get('exploration_ready')
                or not self.valid_stamp(self.tracker[0].get('measurement_stamp'),self.pc['status_timeout_sec'])):
            blockers.append('exploration_posture')
        sample=self.scout_scene if self.scout_enabled else self.scene
        if (not self.active_scene_fresh() or sample[0].get('session')!=self.session
                or sample[0].get('cycle')!=self.cycle or sample[0].get('request')!=self.request_id):
            blockers.append('search_camera')
        if not self.auxiliary_start_ready():
            blockers.append('harvest_mechanism')
        if self.mode=='navigation':
            if self.straight:
                if self.straight.origin is None:
                    blockers.append('straight_odometry')
            else:
                if not self.route:
                    blockers.append('patrol_route')
                if self.nav_client is None or not self.nav_client.server_is_ready():
                    blockers.append('navigation_server')
                if self.preparation_tf is not None and (self.odom is None or not self.odom[0]['frame']
                        or not self.preparation_tf.can_transform(
                            self.nc['frame_id'],self.odom[0]['frame'],Time())):
                    blockers.append('map_pose')
        return blockers

    def step(self,now):
        if self.state=='IDLE' and (self.pending_start or self.pending_prepare):
            if (self.fresh(self.tracker) and self.fresh(self.scene) and self.valid_stamp(
                    self.scene[0]['capture_stamp'],self.cfg['selection']['observation_max_age_sec'])):
                self.preparing_initialization=self.pending_prepare
                self.pending_prepare=False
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
        if self.straight and (len(self.get_publishers_info_by_topic('/crawler_pwms'))>1
                or len(self.get_publishers_info_by_topic(self.nc['odom_topic']))>1):
            self.fault('straight_competing_crawler_nodes')
        if not self.fresh(self.tracker):
            self.fault('tracker_state_stale')
        elif self.tracker[0].get('fault'):
            self.fault('tracker_fault: '+self.tracker[0]['fault'])
        if self.state in ('STOPPED','FAULT'):
            self.cancel_navigation()
            return
        if self.state=='RECOVERY_REQUIRED':
            self.cancel_navigation()
            if (now-self.started>self.nc['stop_timeout_sec'] and not self.base_stopped() and
                    self.odom is not None and now-self.odom[1]<=self.nc['odom_timeout_sec']):
                self.fault('base_failed_to_stop_during_recovery')
            return
        if self.state=='RECOVERING':
            self.step_recovery(now)
            return
        if self.tracker[0].get('expired_mission_request')==[self.session,self.cycle,self.request_id]:
            self.fault('mission_command_lease_expired')
            return
        if self.state.startswith('HOOK_') and (self.hook is None or
                now-self.hook[1]>self.pc['status_timeout_sec']):
            self.fault('hook_observer_heartbeat_stale')
            return
        if (self.state in ('PATROL','STOPPING_BASE','COARSE_ALIGNMENT','D405_ACQUIRE',
                'APPROACH','SETTLING','HOLD','RETURNING','STOPPING_FOR_POSTURE',
                'RESTORING_EXPLORATION') or self.state.startswith('HOOK_')) and not self.valid_stamp(
                self.tracker[0].get('measurement_stamp'),self.pc['status_timeout_sec']):
            self.fault('motor_measurement_stale')
            return
        # Homing, posture restoration and coarse alignment have fixed goals.
        # Monitor measured motion while they run and require a fresh camera
        # scene again when selecting or tracking a target.
        scout_state=self.uses_scout_scene()
        scout_grace=(scout_state and now-self.started<=max(1.0,
            float(self.scout_cfg.get('frame_timeout_sec',1.0))*1.5))
        handover_grace=(self.state=='D405_ACQUIRE' and now-self.started<=self.pc['camera_timeout_sec'])
        if (self.state not in ('WAIT_BASE_STOP','INITIALIZING','RETURNING',
                'RESTORING_EXPLORATION','COARSE_ALIGNMENT','PREPARING_SEARCH','READY_TO_START')
                and not (scout_grace or handover_grace) and not self.active_scene_fresh()):
            self.fault('d435_scout_stale' if scout_state else 'camera_scene_stale')
            return
        if self.mode=='navigation' and self.state not in ('WAIT_BASE_STOP',) and (
                self.odom is None or now-self.odom[1]>self.nc['odom_timeout_sec']):
            self.fault('wheel_odometry_stale')
            return
        if (self.state in ('INITIALIZING','RETURNING','WAIT_ROUTE','HOLD','RESTORING_EXPLORATION',
                'COARSE_ALIGNMENT','D405_ACQUIRE','PREPARING_SEARCH','READY_TO_START')
                or self.state.startswith('HOOK_')) and not self.base_stopped():
            reason=('base_moved_during_d405_acquisition' if self.state in ('COARSE_ALIGNMENT','D405_ACQUIRE')
                    else 'base_moved_during_hold' if self.state=='HOLD'
                    else 'base_moved_during_owned_mechanism_motion')
            self.fault(reason)
            return
        if self.state in ('APPROACH','SETTLING','COARSE_ALIGNMENT') and self.tracker[0].get('motion_issue'):
            self.fault('nonfatal_motion_limit: '+self.tracker[0]['motion_issue'])
            return
        if self.state=='WAIT_BASE_STOP':
            if self.base_stopped() and self.nav_idle():
                self.transition('INITIALIZING','base stopped; initialize origins and exploration posture','RETURN')
            elif now-self.started>self.nc['stop_timeout_sec']:
                self.fault('base_stop_or_stationary_confirmation_timeout')
        elif self.state in ('INITIALIZING','RETURNING'):
            arm_ready=(self.expected_tracker('RETURN') and self.tracker[0]['arrived'] and self.tracker[0]['stopped'])
            initial=self.state=='INITIALIZING'
            auxiliary_ready=(self.finish_initialization(arm_ready) if initial
                             else self.finish_return(arm_ready))
            if self.state not in ('INITIALIZING','RETURNING'):
                return
            if arm_ready and auxiliary_ready:
                self.target=None
                self.target_source='none'
                limit = self.stop_approach_limit
                if limit is not None and limit.reached:
                    if self.mode == 'stationary':
                        self.transition('PREPARING_SEARCH',
                            'truss approach limit reached in stationary mode; wait for operator start', 'EXPLORE')
                        return
                    if not limit.waiting_for_travel:
                        limit.record_return(self.current_base_position(now))
                        self.navigation_event('approach_limit_wait_for_travel',
                            attempts=limit.attempts, minimum_displacement_m=limit.minimum_displacement_m)
                if self.state=='INITIALIZING' and self.preparing_initialization:
                    self.preparing_initialization=False
                    self.transition('PREPARING_SEARCH','exploration posture measured; wait for search inputs','EXPLORE')
                    return
                destination='PATROL' if self.mode=='stationary' or self.straight or self.route else 'WAIT_ROUTE'
                if not self.scene_fresh() and self.rc['enabled']:
                    self.begin_recovery('camera_scene_stale','observation',destination,'EXPLORE')
                elif not self.scene_fresh():
                    self.fault('camera_scene_stale')
                else:
                    self.transition(destination,'exploration pose measured; saved patrol goal will resume','EXPLORE')
            elif now-self.started>self.cfg['mechanism']['initialization_timeout_sec']:
                self.fault('auxiliary_initialization_timeout' if arm_ready else 'exploration_motion_timeout')
        elif self.state in ('PREPARING_SEARCH','READY_TO_START'):
            blockers=self.preparation_blockers()
            if self.state=='PREPARING_SEARCH' and not blockers:
                self.transition('READY_TO_START','preparation complete; call /patrol/start',keep_request=True)
            elif self.state=='READY_TO_START' and blockers:
                self.transition('PREPARING_SEARCH','waiting for '+', '.join(blockers),keep_request=True)
        elif self.state=='STOPPING_FOR_POSTURE':
            # Keep the exact saved navigation goal/index. No correction motion
            # is requested until cancellation completes and wheel odometry stops.
            self.cancel_navigation()
            if self.nav_idle() and self.base_stopped() and self.expected_tracker('EXPLORE'):
                self.transition('RESTORING_EXPLORATION',
                    'base stopped; correct measured exploration posture','RETURN')
            elif now-self.started>self.nc['stop_timeout_sec']:
                self.fault('exploration_correction_base_stop_timeout')
        elif self.state=='RESTORING_EXPLORATION':
            if (self.expected_tracker('RETURN') and self.tracker[0]['arrived']
                    and self.tracker[0]['stopped'] and self.tracker[0].get('exploration_ready')):
                self.navigation_event('posture_correction_complete',attempt=self.exploration_correction_attempts)
                destination='PATROL' if self.mode=='stationary' or self.straight or self.route else 'WAIT_ROUTE'
                if not self.scene_fresh() and self.rc['enabled']:
                    self.begin_recovery('camera_scene_stale','observation',destination,'EXPLORE')
                elif not self.scene_fresh():
                    self.fault('camera_scene_stale')
                else:
                    self.transition(destination,'exploration posture corrected; resume saved patrol goal','EXPLORE')
            elif now-self.started>self.cfg['mechanism']['return_timeout_sec']:
                self.fault('exploration_correction_motion_timeout')
        elif self.state=='WAIT_ROUTE':
            if self.route:
                self.transition('PATROL','patrol route available','EXPLORE')
        elif self.state=='PATROL':
            if not self.expected_tracker('EXPLORE'):
                self.exploration_not_ready_since=None
                self.exploration_ready_since=None
                return
            if not self.tracker[0].get('exploration_ready'):
                self.exploration_ready_since=None
                if self.exploration_not_ready_since is None:
                    self.exploration_not_ready_since=now
                    self.get_logger().warning('Exploration posture temporarily not ready; crawler output inhibited: '+
                        json.dumps(self.tracker[0].get('exploration_check',{}),allow_nan=False))
                elapsed=now-self.exploration_not_ready_since
                # The velocity gate sends zero immediately. A short loss may
                # recover by itself; sustained loss requests the existing bounded
                # return trajectory, after a measured stop of the crawler.
                if (self.pc['exploration_correction_enabled'] and
                        elapsed>=self.pc['exploration_correction_confirm_sec']):
                    if self.exploration_correction_attempts>=self.pc['exploration_correction_max_attempts']:
                        self.recovery_required('exploration_correction_attempts_exhausted')
                    else:
                        self.exploration_correction_attempts+=1
                        self.navigation_event('posture_correction_requested',
                            attempt=self.exploration_correction_attempts,
                            diagnostics=self.tracker[0].get('exploration_check',{}))
                        self.transition('STOPPING_FOR_POSTURE',
                            'preserve patrol goal and stop base before posture correction','EXPLORE')
                        self.cancel_navigation()
                elif not self.pc['exploration_correction_enabled'] and elapsed>=self.pc['settle_timeout_sec']:
                    self.get_logger().error('Exploration readiness timeout: '+
                        json.dumps(self.tracker[0].get('exploration_check',{}),allow_nan=False))
                    self.fault('exploration_posture_drift')
                return
            self.exploration_not_ready_since=None
            if self.exploration_ready_since is None:
                self.exploration_ready_since=now
            if now-self.exploration_ready_since>=self.pc['settle_timeout_sec']:
                # A new incident is allowed only after a continuous stable hold.
                self.exploration_correction_attempts=0
                self.recovery_attempts={kind: count for kind,count in self.recovery_attempts.items()
                                        if kind=='straight_travel'}
            if self.mode=='navigation' and not self.straight:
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
            limit = self.stop_approach_limit
            if limit is not None:
                waiting = limit.waiting_for_travel
                if not limit.allows_selection(self.current_base_position(now), mobile=self.mode=='navigation'):
                    # Keep PATROL and EXPLORE active so camera stability accumulates during travel.
                    self.last_selection = -math.inf
                    return
                if waiting:
                    self.navigation_event('approach_limit_travel_complete',
                                          minimum_displacement_m=limit.minimum_displacement_m)
            if now-self.last_selection>=1./self.cfg['selection']['rate_hz']:
                self.last_selection=now
                source='d435' if self.scout_enabled else 'd405'
                sample=self.scout_scene if source=='d435' else self.scene
                if sample is None:
                    return
                s=sample[0]
                if source=='d435' and (s.get('session')!=self.session or
                        s.get('cycle')!=self.cycle or s.get('request')!=self.request_id):
                    return
                if source=='d405' and (s.get('session')!=self.session or
                        s.get('cycle')!=self.cycle or s.get('request')!=self.request_id):
                    return
                if not self.valid_stamp(s['capture_stamp'],self.cfg['selection']['observation_max_age_sec']):
                    return
                base,camera=self.target_context()
                capture_base=(self.odom_pose_at(s['capture_stamp']) if source=='d435' else base)
                if source=='d435' and capture_base is None:
                    self.get_logger().warning(
                        'D435 candidate withheld: no odometry synchronized to its capture timestamp',
                        throttle_duration_sec=3.0)
                    return
                groups=s['groups']
                group_points={}
                if source=='d435':
                    group_points={
                        group['id']: self.tracking_point_to_odom(group['center_tracking_m'], capture_base)
                        for group in groups if group.get('center_tracking_m') is not None
                    }
                    matched=self.memory.matched_metric_groups(
                        group_points, self.scout_cfg.get('serial_number','D435'),
                        self.ros_time(), self.cfg['memory']['metric_position_radius_m'])
                    if matched:
                        self.get_logger().info(
                            f'D435 remembered truss excluded: {sorted(matched)}',
                            throttle_duration_sec=3.0)
                    groups=[group for group in groups if group['id'] not in matched]
                target=choose_group(groups,self.cfg['selection'],s['target_pixel'],s['width'],s['height'],
                    self.ros_time(),None if source=='d435' else self.memory,base,camera,
                    require_metric=(source=='d435'),source=source)
                if target is not None:
                    target_map=group_points.get(target['id'])
                    if source=='d435':
                        self.get_logger().info(
                            f"D435 selected truss {target['id']}: height={target['center_tracking_m'][2]*1000:.1f}mm, "
                            f"confirmed={target['detection_fraction']:.0%} of "
                            f"{target['detection_window_frames']} frames")
                    if limit is not None:
                        limit.record_attempt(self.current_base_position(now))
                    self.target=target
                    self.target_source=source
                    self.scout_target_world=(list(target['center_tracking_m']) if source=='d435' else None)
                    self.scout_target_map=target_map if source=='d435' else None
                    self.scout_target_id=target.get('id') if source=='d435' else None
                    self.scout_camera_name=(self.scout_cfg.get('serial_number','D435')
                                            if source=='d435' else None)
                    self.selection_context=(capture_base,camera)
                    self.cycle+=1
                    self.retarget_reference_m=None
                    self.retarget_used_ids.clear()
                    self.retarget_count=0
                    self.last_target_seen=now
                    self.arrival.since=None
                    reason=('candidate locked; pause straight patrol' if self.straight
                        else 'candidate locked; cancel saved Nav2 goal')
                    self.transition('STOPPING_BASE',reason,'EXPLORE')
                    self.cancel_navigation()
        elif self.state=='STOPPING_BASE':
            self.cancel_navigation()
            observation=self.locked_target_observation()
            if observation is not None:
                self.last_target_seen=now
            if now-self.last_target_seen>self.cfg['selection']['lost_timeout_sec']:
                self.fault('target_lost_during_base_stop')
            elif (self.nav_idle() and self.base_stopped() and observation is not None
                    and self.expected_tracker('EXPLORE') and self.tracker[0]['stopped']):
                if self.stop_approach_limit is not None:
                    self.stop_approach_limit.record_stop(self.current_base_position(now))
                if self.target_source=='d435':
                    selected=observation.get('selected') or {}
                    point=selected.get('center_tracking_m')
                    if point is None or not all(math.isfinite(float(v)) for v in point):
                        self.fault('d435_target_metric_missing_after_stop')
                    else:
                        if 'reassociated_scout_point' in observation:
                            self.get_logger().info(
                                f"D435 target reassociated at measured stop: {self.target['id']} -> {selected['id']}")
                            self.target=selected
                            self.scout_target_id=selected['id']
                        capture_base=self.odom_pose_at(observation['capture_stamp'])
                        if capture_base is not None:
                            self.scout_target_map=self.tracking_point_to_odom(point,capture_base)
                        self.scout_target_world=list(map(float,point))
                        self.transition('COARSE_ALIGNMENT',
                            'base measured stopped; move D405 toward D435-scoped fruit group','COARSE')
                else:
                    reason=('straight patrol paused; base measured stopped' if self.straight
                        else 'Nav2 terminal and base measured stopped')
                    self.transition('APPROACH',reason,'APPROACH')
            elif now-self.started>self.nc['stop_timeout_sec']:
                self.fault('navigation_cancel_or_measured_stop_timeout')
        elif self.state=='COARSE_ALIGNMENT':
            # The tracker owns the latched 3D destination. D435 can lose sight
            # of the truss as the stage moves toward it.
            if self.tracker[0].get('ik_status')=='unreachable':
                self.fault('d435_coarse_pose_unreachable')
                return
            if self.expected_tracker('COARSE') and self.tracker[0].get('arrived') and self.tracker[0].get('stopped'):
                self.target=None
                self.target_source='none'
                self.transition('D405_ACQUIRE',
                    'coarse pose reached and measured stopped; acquire a ripe fruit group with D405','HOLD')
            elif now-self.started>self.scout_cfg['coarse_timeout_sec']+2.0:
                self.fault('d405_coarse_alignment_timeout')
        elif self.state=='D405_ACQUIRE':
            self.step_d405_acquire(now)
        elif self.state in ('APPROACH','SETTLING'):
            if not self.base_stopped():
                self.fault('base_moved_during_approach')
                return
            s=self.locked_observation()
            if s is not None:
                self.last_target_seen=now
                if not self.retarget_count and (s.get('selected') or {}).get('center_tracking_m') is not None:
                    self.retarget_reference_m=s['selected']['center_tracking_m']
            elif now-self.last_target_seen>self.cfg['selection']['lost_timeout_sec']:
                self.fault('target_lost_or_group_ambiguous')
                return
            if s and s.get('approach_fault'):
                self.fault('vision_approach_fault: '+s['approach_fault'])
                return
            if self.tracker[0].get('ik_status')=='unreachable':
                if self.unreachable_since is None:
                    self.unreachable_since=now
                if now-self.unreachable_since>=self.rc['unreachable_confirm_sec']:
                    self.fault('unreachable_arm_or_stage_goal')
                return
            self.unreachable_since=None
            if self.state=='APPROACH':
                if now-self.started>self.pc['approach_timeout_sec']:
                    self.fault('approach_timeout')
                elif s and self.arrival.update(s,now):
                    self.completion_snapshot=copy.deepcopy(s)
                    self.transition('SETTLING','within arrival tolerance; hold and measure stop','HOLD')
            else:
                within_arrival=False
                if s:
                    within_arrival=self.arrival.update(s,now,relaxed=True)
                    if self.arrival.since is None and self.settle_outside_since is None:
                        self.settle_outside_since=now
                    elif self.arrival.since is not None:
                        self.settle_outside_since=None
                    if (self.settle_outside_since is not None and
                            now-self.settle_outside_since>=self.cfg['arrival'].get('settle_exit_confirm_sec',0.)):
                        self.transition('APPROACH','target left exit tolerance before completion','APPROACH')
                        return
                if (within_arrival and self.expected_tracker('HOLD')
                      and self.tracker[0]['stopped']
                      and self.tracker[0].get('yaw') is not None and abs(math.remainder(
                        self.tracker[0]['yaw']-self.approach_yaw_rad,
                        2*math.pi))<=self.cfg['arrival']['yaw_rad']):
                    self.report('approach_complete','held with measured stop; awaiting c')
                    self.transition('HOLD','approach_complete; '+('click fruit then h for hook observation'
                        if self.hook_enabled else 'c returns to saved patrol goal'),'HOLD')
                if self.state=='SETTLING' and now-self.started>self.pc['settle_timeout_sec']:
                    self.fault('mechanism_failed_to_settle')
        elif self.state=='HOLD':
            if not self.base_stopped():
                self.fault('base_moved_during_hold')
        elif self.state=='HOOK_OBSERVING':
            hc=self.cfg['hook_observation']
            if self.hook_fresh():
                d=self.hook[0]
                if d.get('outcome'):
                    if d['outcome'].get('accepted'):
                        self.hook_confirmed=copy.deepcopy(d['outcome'])
                        self.report('hook_aim_confirmed',json.dumps(self.hook_confirmed))
                        self.transition('HOOK_CONFIRMED','AIM CONFIRMED (observation only); c returns','HOLD')
                    else:
                        self.next_hook_view(d['outcome']['reason'])
                    return
            if now-self.started>hc['capture_sec']+hc['capture_wait_timeout_sec']:
                if not self.hook_fresh():
                    self.fault('hook_observer_state_stale')
                else:
                    self.next_hook_view('capture_timeout_or_target_not_observed')
        elif self.state=='HOOK_MOVING':
            if self.expected_tracker('VIEW'):
                if self.tracker[0].get('view_error'):
                    self.next_hook_view(self.tracker[0]['view_error'])
                elif self.tracker[0]['arrived'] and self.tracker[0]['stopped']:
                    self.hook_capture()
            if self.state=='HOOK_MOVING' and now-self.started>self.cfg['hook_observation']['view_timeout_sec']:
                self.next_hook_view('hook_view_timeout')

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
