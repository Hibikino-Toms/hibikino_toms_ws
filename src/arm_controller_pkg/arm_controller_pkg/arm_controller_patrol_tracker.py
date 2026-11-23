"""Stage tracker with leased mission ownership and measured exploration return.

All motor I/O remains on the inherited single control timer. Subscription
callbacks only replace commands. Legacy stage/XY executables are unaffected.
"""
import json
import math
import time
import uuid
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from std_msgs.msg import String, Float64MultiArray

from .arm_controller_stage_tracker import StageTracker
from .modules.joint_startup import JointStartup
from .modules.stage_tracking import LateralArmPlanner, ConcurrentPixelZ, YStopFence


class PatrolTracker(StageTracker):
    def __init__(self):
        super().__init__()
        self.declare_parameter('mission_config', '')
        import yaml
        with open(self.get_parameter('mission_config').value,encoding='utf-8') as stream:
            self.mission_cfg=yaml.safe_load(stream)
        self.mc=self.mission_cfg['mechanism']
        self.boot_id=uuid.uuid4().hex
        self.owner=None
        self.request=None
        self.applied=None
        self.mode='DISABLED'
        self.motion=None
        self.move_started=None
        self.z_move_id=None
        self.return_y_home=False
        self.return_stop_fence=None
        self.samples=deque()
        self.stopped=False
        self.arrived=False
        self.last_visual_stamp=0.
        self.last_visual=None
        self.measurement_stamp=None
        self.last_measured_q=None
        self.control_busy=False
        self.status_pub=self.create_publisher(String,'/patrol/tracker_state',1)
        self.mission_sub=self.create_subscription(String,'/patrol/command',self.command_callback,1,
                                                  callback_group=self.goal_group)
        self.visual_sub=self.create_subscription(String,'/patrol/visual_command',self.visual_callback,1,
                                                 callback_group=self.goal_group)
        # Startup handshakes are bounded but may take several seconds. Publish
        # ownership/status while they run, without fabricating a fresh measured
        # position. Normal motion separately requires a fresh measurement stamp.
        self.mission_status_timer=self.create_timer(.1,self.publish_mission_state,callback_group=self.goal_group)
        q=np.radians(self.mc['exploration_joints_deg'])
        if q.shape!=(3,) or not np.isfinite(q).all() or np.any(q<self.solver.limits[:,0]) or np.any(q>self.solver.limits[:,1]):
            raise ValueError('exploration_joints_deg outside joint limits')
        if not 0<=self.mc['exploration_y_m']<=self.stage_cfg['goal_max_m']:
            raise ValueError('exploration_y_m outside Y operating bounds')
        if not self.z_control.cfg['min_position_m']<=self.mc['exploration_z_m']<=self.z_control.cfg['max_position_m']:
            raise ValueError('exploration_z_m outside Z operating bounds')
        # Use the requested exploration joint posture for both inherited startup
        # segments; homing still precedes these measured motions.
        self.startup_motion=JointStartup([q.tolist()],self.solver.limits,
            self.get_parameter('max_joint_velocity_rad_s').value,
            self.get_parameter('max_joint_acceleration_rad_s2').value,
            self.mc['minimum_return_duration_sec'], self.mc['return_timeout_sec'],
            self.mc['joint_arrival_rad'])
        self.config['startup']['demo_joints_deg']=list(self.mc['exploration_joints_deg'])

    def command_callback(self,msg):
        try:
            d=json.loads(msg.data)
            now=self.get_clock().now().nanoseconds/1e9
            if (d['tracker_boot']!=self.boot_id or d['mode'] not in ('RETURN','EXPLORE','APPROACH','HOLD','STOP')
                    or not isinstance(d['session'],str) or not d['session']
                    or type(d['cycle']) is not int or type(d['request']) is not int
                    or d['cycle']<0 or d['request']<0
                    or not math.isfinite(d['stamp']) or not -.05<=now-d['stamp']<=.5):
                return
            with self.goal_lock:
                if self.owner is not None and d['session']!=self.owner:
                    return
                old=self.request
                if old and (d['request']<old[0]['request'] or d['cycle']<old[0]['cycle']
                            or d['stamp']<=old[0]['stamp']):
                    return
                if old and d['request']==old[0]['request'] and any(d.get(k)!=old[0].get(k) for k in ('mode','cycle','target_id','vision_boot')):
                    return
                self.owner=d['session']
                self.request=(d,time.monotonic())
        except (ValueError,KeyError,TypeError):
            return

    def visual_callback(self,msg):
        try:
            d=json.loads(msg.data)
            now=self.get_clock().now().nanoseconds/1e9
            request=self.request
            if (request is None or self.mode!='APPROACH' or request[0]['mode']!='APPROACH'
                    or time.monotonic()-request[1]>self.mc['command_lease_sec']
                    or any(d.get(k)!=request[0].get(k) for k in ('session','cycle','request','target_id','vision_boot'))
                    or d['tracker_boot']!=self.boot_id or not math.isfinite(d['stamp'])
                    or not -.05<=now-d['stamp']<=self.z_control.cfg['observation_timeout_sec']
                    or d['stamp']<=self.last_visual_stamp):
                return
            goal=d.get('goal')
            z=d.get('z')
            if type(d.get('final_alignment',False)) is not bool:
                return
            if goal is not None and (len(goal)!=3 or not np.isfinite(goal).all()):
                return
            if z is not None and (len(z)!=3 or not np.isfinite(z).all() or z[1]<=0 or z[2] not in (-1,1)):
                return
            self.last_visual_stamp=d['stamp']
            self.last_visual=(d,time.monotonic())
            if goal is not None:
                p=PoseStamped()
                p.header.frame_id=self.get_parameter('frame_id').value
                p.header.stamp.sec=int(d['stamp'])
                p.header.stamp.nanosec=int((d['stamp']-int(d['stamp']))*1e9)
                p.pose.position.x,p.pose.position.y=map(float,goal[:2])
                p.pose.position.z=self.current_z()
                p.pose.orientation.z,p.pose.orientation.w=math.sin(goal[2]/2),math.cos(goal[2]/2)
                StageTracker.goal_callback(self,p)
            if z is not None:
                with self.goal_lock:
                    self.z_control.observe_pixel(*z,d['target_id'],d['stamp'],time.monotonic())
        except (ValueError,KeyError,TypeError):
            return

    # Public legacy visual topics never grant mission motion authority.
    def goal_callback(self,msg):
        return

    def z_observation_callback(self,msg):
        return

    def vision_hold_callback(self,msg):
        if getattr(self,'mode',None)=='APPROACH':
            super().vision_hold_callback(msg)

    def xy_hold_callback(self,msg):
        if getattr(self,'mode',None)=='APPROACH':
            super().xy_hold_callback(msg)

    def _enter(self,command):
        self.mode=command['mode']
        self.applied=(command['session'],command['cycle'],command['request'])
        self.latest=None
        self.last_visual=None
        self.last_visual_stamp=self.get_clock().now().nanoseconds/1e9
        self.hold_sent=False
        self.motion=None
        self.arrived=False
        self.samples.clear()
        self.move_started=time.monotonic()
        self.return_stop_fence=None
        if self.backend_active:
            self.y_control.hold('mission_'+self.mode.lower())
            self.y_control.backend.send('YSTOP')
            if self.mode=='RETURN':
                self.return_stop_fence=YStopFence(self.y_control.state,time.monotonic(),
                    self.stage_cfg['settle_sec'])
            self.z_control.backend.stop()
            # New approach cycles intentionally reset observation identities and
            # budgets. A short loss within a cycle retains the original budget.
            old=self.z_control
            self.z_control=ConcurrentPixelZ(old.cfg,old.backend)
            self.z_control.state=old.state
            self.z_control.phase='IDLE'
            self.z_control.parallel_active=True
        if self.mode=='RETURN' and self.tracking_ready:
            self._prepare_return()

    def _prepare_return(self):
        self.motion=self._return_motion()
        self.z_move_id=None
        self.move_started=time.monotonic()
        # Zero is the physical lower switch, not an ordinary position target.
        # Use the existing measured homing protocol rather than risk coasting
        # into LOWER_LIMIT on a normal YGOAL(0).
        self.return_y_home=(self.mc['exploration_y_m']==0 and
            not (self.y_control.state['homed'] and self.y_control.state['limit_active']))
        if self.return_y_home:
            self.y_control.phase='STARTUP'
            self.y_control.automatic_home=True
            self.y_control.home_attempted=False
            self.y_control.release_attempted=False
            self.y_control.started=time.monotonic()

    def _return_motion(self):
        return JointStartup([np.radians(self.mc['exploration_joints_deg']).tolist()],self.solver.limits,
            self.get_parameter('max_joint_velocity_rad_s').value,
            self.get_parameter('max_joint_acceleration_rad_s2').value,
            self.mc['minimum_return_duration_sec'],self.mc['return_timeout_sec'],self.mc['joint_arrival_rad'])

    def _measure_stop(self,q,y,z,now):
        self.samples.append((now,np.r_[q,y,z]))
        window=self.mc['stop_window_sec']
        while len(self.samples)>1 and self.samples[1][0]<now-window:
            self.samples.popleft()
        if len(self.samples)<3 or now-self.samples[0][0]<window*.9:
            self.stopped=False
            return
        values=np.array([p[1] for p in self.samples])
        gaps=np.diff([p[0] for p in self.samples])
        span=np.ptp(values,axis=0)
        self.stopped=bool(gaps.max()<.3 and span[:3].max()<=self.mc['stop_joint_span_rad']
            and span[3:].max()<=self.mc['stop_linear_span_m']
            and self.y_control.state['phase']==0 and self.y_control.state['direction']==0
            and not self.z_control.state['busy'])

    def _control_tick(self):
        if not hasattr(self,'boot_id'):
            return
        now=time.monotonic()
        request=self.request
        if request is None:
            self.diag['reason']='mission_start_required'
            return
        if now-request[1]>self.mc['command_lease_sec']:
            if self.backend_active and not self.activation_failed:
                self._fault('mission_command_lease_expired; restart required')
            return
        if self.activation_failed:
            super()._control_tick()
            return
        command=request[0]
        token=(command['session'],command['cycle'],command['request'])
        if self.applied!=token:
            self._enter(command)
        if not self.tracking_ready:
            if self.mode not in ('RETURN','EXPLORE'):
                # Interrupt startup immediately; all further initialization needs
                # an explicit restart rather than resuming an old home command.
                if self.backend_active:
                    self._fault('mission_stopped_during_initialization')
                return
            super()._control_tick()
            if self.tracking_ready:
                self._prepare_return()
            return
        if self.mode=='APPROACH':
            # During final depth-confirmed alignment, use a tighter Z band so
            # Y approach cannot enlarge a residual vertical error just below
            # the original 1/10 trigger and prevent arrival indefinitely.
            visual=self.last_visual
            near=(visual is not None and time.monotonic()-visual[1]<=self.z_control.cfg['observation_timeout_sec']
                  and visual[0].get('final_alignment') and visual[0].get('z') is not None)
            if near:
                height=visual[0]['z'][1]
                self.z_control.cfg['trigger_ratio']=self.mission_cfg['arrival']['z_final_trigger_px']/height
                self.z_control.cfg['stop_ratio']=self.mission_cfg['arrival']['z_final_stop_px']/height
            else:
                self.z_control.cfg['trigger_ratio']=self.config['z_tracking']['trigger_ratio']
                self.z_control.cfg['stop_ratio']=self.config['z_tracking']['stop_ratio']
            super()._control_tick()
            q=self.diag.get('measured_joints')
            if q is not None:
                self._measure_stop(q,self.stage_position(),self.current_z(),time.monotonic())
            return
        try:
            self.y_control.poll(now)
            self.z_control.state=self.z_control.backend.tick(now)
            if self.z_control.state is None or not self.z_control.state['homed']:
                raise RuntimeError('Z state missing or not homed during owned motion')
            q=self.backend.read_joints()
            y,z=self.stage_position(),self.current_z()
            if self.mode=='RETURN' and self.return_stop_fence is not None:
                if now-self.move_started>self.mc['return_timeout_sec']:
                    raise RuntimeError('Y stop acknowledgement timeout before exploration return')
                if not self.return_stop_fence.ready(self.y_control.state,time.monotonic()):
                    self.send_command(self.last_command)
                    self.diag.update(reason='exploration_y_waiting_for_fresh_stop',measured_joints=list(q))
                    self.publish_actual(self.solver.forward_kinematics(q))
                    self.stopped=False
                    return
                self.return_stop_fence=None
                self.get_logger().info('Exploration return: fresh Y stop/IDLE verified before homing')
            if self.mode=='RETURN' and self.return_y_home:
                if now-self.move_started>self.mc['return_timeout_sec']:
                    raise RuntimeError('Y exploration homing timeout')
                if not self.y_control.startup(time.monotonic()):
                    self.send_command(q)
                    self.last_command=list(q)
                    self.diag.update(reason='exploration_y_homing',measured_joints=list(q))
                    self.publish_actual(self.solver.forward_kinematics(q))
                    self.stopped=False
                    return
                self.return_y_home=False
                y=self.stage_position()
            if y is None:
                raise RuntimeError('Y reference lost during mission; restart required')
            self.publish_actual(self.solver.forward_kinematics(q))
            self.joints_pub.publish(Float64MultiArray(data=list(q)))
            self._measure_stop(q,y,z,time.monotonic())
            if self.mode=='RETURN':
                if now-self.move_started>self.mc['return_timeout_sec']:
                    raise RuntimeError('exploration return timeout')
                if self.motion is None:
                    self.motion=self._return_motion()
                cmd,done=self.motion.step(q,time.monotonic())
                if max(abs(np.asarray(self.last_command)-q))>self.get_parameter('max_following_error_rad').value:
                    raise RuntimeError('following error during exploration return')
                self.send_command(cmd)
                self.last_command=list(cmd)
                if self.mc['exploration_y_m']!=0:
                    self.y_control.command(self.mc['exploration_y_m'],time.monotonic())
                if self.z_move_id is None and not self.z_control.state['busy']:
                    self.z_move_id=self.z_control.backend.move(self.mc['exploration_z_m'],self.z_control.cfg['speed_m_s'])
                self.arrived=bool(done and abs(y-self.mc['exploration_y_m'])<=self.mc['linear_arrival_m']
                    and abs(z-self.mc['exploration_z_m'])<=self.mc['linear_arrival_m']
                    and self.z_control.state['command_id']==self.z_move_id and self.stopped)
            else:
                self._hold_planar(q,'mission_'+self.mode.lower())
                if self.z_control.state['busy']:
                    self.z_control.backend.stop()
                self.arrived=False
            self.last_tick=time.monotonic()
            self.diag.update(reason='mission_'+self.mode.lower(),measured_joints=list(q),
                actual_pose=self.solver.forward_kinematics(q).tolist())
        except Exception as exc:
            self._fault(str(exc))

    def control_tick(self):
        self.control_busy=True
        try:
            super().control_tick()
            if self.diag.get('measured_joints') is not None:
                self.last_measured_q=list(self.diag['measured_joints'])
                self.measurement_stamp=self.get_clock().now().nanoseconds/1e9
        finally:
            self.control_busy=False
        self.publish_mission_state()

    def publish_mission_state(self):
        if not hasattr(self,'boot_id') or not rclpy.ok():
            return
        # The base timer clears its scratch diagnostics before a serial read.
        # A concurrent status heartbeat must use the last completed measurement
        # and its original time, rather than report a transient missing pose.
        q=self.last_measured_q
        y,z=self.stage_position(),self.current_z()
        payload=dict(boot_id=self.boot_id,stamp=self.get_clock().now().nanoseconds/1e9,
            session=self.owner,cycle=None if self.request is None else self.request[0]['cycle'],
            request=None if self.applied is None else self.applied[2],mode=self.mode,
            initialized=self.tracking_ready,arrived=self.arrived,stopped=self.stopped,
            measurement_stamp=self.measurement_stamp,control_busy=self.control_busy,
            fault=getattr(self,'fault_detail',None) if self.activation_failed else None,
            joints=q,y_m=y,z_m=z,
            yaw=None if q is None else float(self.solver.forward_kinematics(q)[2]),
            control_reason=self.diag.get('reason'),compute_sec=self.diag.get('compute_sec'),
            ik_status=self.stage_goal_check,
            homed_y=self.y_control.state is not None and self.y_control.state['homed'],
            homed_z=self.z_control.state is not None and self.z_control.state['homed'])
        payload['exploration_ready']=bool(q is not None and y is not None and self.tracking_ready and self.stopped
            and max(abs(np.asarray(q)-np.radians(self.mc['exploration_joints_deg'])))<=self.mc['joint_arrival_rad']
            and abs(y-self.mc['exploration_y_m'])<=self.mc['linear_arrival_m']
            and abs(z-self.mc['exploration_z_m'])<=self.mc['linear_arrival_m'])
        self.status_pub.publish(String(data=json.dumps(payload,allow_nan=False)))


def main(args=None):
    rclpy.init(args=args)
    node=None
    executor=MultiThreadedExecutor(num_threads=2)
    try:
        node=PatrolTracker()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
