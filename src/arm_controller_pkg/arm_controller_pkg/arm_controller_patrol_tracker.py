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
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from std_msgs.msg import String, Float64MultiArray

from .arm_controller_stage_tracker import StageTracker
from .modules.can_mixed_backend import DynamixelFeedbackLost
from .modules.stage_tracking import LateralArmPlanner, ConcurrentPixelZ, YStopFence
from .modules.patrol_view import camera_pose, orbit, scout_coarse_goal


class PatrolTracker(StageTracker):
    parallel_return_axes = False

    def __init__(self):
        super().__init__()
        self.declare_parameter('mission_config', '')
        import yaml
        with open(self.get_parameter('mission_config').value,encoding='utf-8') as stream:
            self.mission_cfg=yaml.safe_load(stream)
        self.mc=self.mission_cfg['mechanism']
        recovery=self.mission_cfg.get('recovery',{})
        self.z_control.cfg['observation_timeout_sec']=max(self.z_control.cfg['observation_timeout_sec'],
            recovery.get('observation_max_age_sec',0.4))
        self.motion_issue=None
        self.expired_mission_token=None
        self.paused_z_budget=None
        self.boot_id=uuid.uuid4().hex
        self.camera_tf=TransformBroadcaster(self)
        self.view_error=None
        self.owner=None
        self.request=None
        self.applied=None
        self.mode='DISABLED'
        self.motion=None
        self.move_started=None
        self.z_move_id=None
        self.return_y_home=False
        self.return_z_home=False
        self.d405_z_move_id=None
        self.d405_z_move_started=None
        self.return_z_home_id=None
        self.return_z_home_started=None
        self.return_stop_fence=None
        self.coarse_goal=None
        self.coarse_error=None
        self.coarse_z_move_id=None
        self.samples=deque()
        self.stopped=False
        self.stop_diagnostics=dict(ready=False,blocking_conditions=['no_measurements'])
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
        requested_q=np.radians(self.mc['exploration_joints_deg'])
        hard_limits=np.radians(np.asarray(self.config.get(
            'joint_limits_deg', np.degrees(self.solver.limits)), dtype=float))
        if (requested_q.shape!=(3,) or not np.isfinite(requested_q).all() or
                hard_limits.shape!=(3,2) or not np.isfinite(hard_limits).all() or
                np.any(requested_q<hard_limits[:,0]) or np.any(requested_q>hard_limits[:,1])):
            raise ValueError('exploration_joints_deg outside physical software limits')
        q=np.clip(requested_q,self.solver.limits[:,0],self.solver.limits[:,1])
        if not np.allclose(q,requested_q,atol=1e-12,rtol=0):
            self.get_logger().warning(
                'exploration_joints_deg moved inside the joint command limits: '
                f'requested_deg={np.degrees(requested_q).round(2).tolist()} '
                f'commanded_deg={np.degrees(q).round(2).tolist()}')
        if not 0<=self.mc['exploration_y_m']<=self.stage_cfg['goal_max_m']:
            raise ValueError('exploration_y_m outside Y operating bounds')
        if not self.z_control.cfg['min_position_m']<=self.mc['exploration_z_m']<=self.z_control.cfg['max_position_m']:
            raise ValueError('exploration_z_m outside Z operating bounds')
        # Use the requested exploration joint posture for both inherited startup
        # segments; homing still precedes these measured motions.
        self.startup_motion=self.waypoint_motion([q.tolist()],self.solver.limits,
            self.get_parameter('max_joint_velocity_rad_s').value,
            self.get_parameter('max_joint_acceleration_rad_s2').value,
            self.mc['minimum_return_duration_sec'], self.mc['return_timeout_sec'],
            self.mc['joint_arrival_rad'])
        self.config['startup']['demo_joints_deg']=list(self.mc['exploration_joints_deg'])

    def command_callback(self,msg):
        try:
            d=json.loads(msg.data)
            now=self.get_clock().now().nanoseconds/1e9
            if (d['tracker_boot']!=self.boot_id or d['mode'] not in ('RETURN','EXPLORE','APPROACH','HOLD','STOP','VIEW','GRAB','COARSE')
                    or d.get('target_source','none') not in ('none','d435','d405')
                    or not isinstance(d['session'],str) or not d['session']
                    or type(d['cycle']) is not int or type(d['request']) is not int
                    or type(d.get('recover_y',False)) is not bool
                    or type(d.get('d405_z_search',False)) is not bool
                    or (d.get('d405_z_search') and (
                        d['mode']!='HOLD' or d.get('target_id') is not None
                        or d.get('target_source','none')!='none' or d.get('recover_y')))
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
                if old and d['request']==old[0]['request'] and any(
                        d.get(k)!=old[0].get(k) for k in ('mode','cycle','target_id','target_fruit_id','target_source',
                                                        'vision_boot','hook_view','recover_y','d405_z_search')):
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
            if (request is None or self.mode!='APPROACH' or self.motion_issue is not None or request[0]['mode']!='APPROACH'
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
        previous_mode=self.mode
        self.expired_mission_token=None
        if previous_mode=='GRAB' or command['mode']=='GRAB':
            self.z_home_after_grab=(command['session'],command['cycle'])
        self.return_z_home=(command['mode']=='RETURN'
            and getattr(self,'z_home_after_grab',None)==(command['session'],command['cycle'])
            and bool(self.mc.get('home_z_on_grab_return',False)))
        self.return_z_home_id=None
        self.return_z_home_started=None
        if previous_mode=='APPROACH' and self.z_control.cycle_started is not None:
            self.paused_z_budget=dict(session=self.applied[0],cycle=self.applied[1],
                travel=self.z_control.cycle_travel,track_id=self.z_control.active_track_id,
                elapsed=max(0.,time.monotonic()-self.z_control.cycle_started))
        self.mode=command['mode']
        self.applied=(command['session'],command['cycle'],command['request'])
        self.latest=None
        self.last_visual=None
        self.last_visual_stamp=self.get_clock().now().nanoseconds/1e9
        self.hold_sent=False
        self.motion=None
        self.view_error=None
        self.stage_goal_check=None
        self.coarse_goal=None
        self.coarse_error=None
        self.coarse_z_move_id=None
        self.d405_z_move_id=None
        self.d405_z_move_started=None
        if self.motion_issue=='mission_command_lease_expired':
            self.motion_issue=None
        if self.mode in ('RETURN','EXPLORE','VIEW','COARSE'):
            self.motion_issue=None
            self.paused_z_budget=None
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
            saved=self.paused_z_budget
            if self.mode=='APPROACH' and saved is not None and (
                    saved['session'],saved['cycle'])==(command['session'],command['cycle']):
                # A pause must not replenish the Z travel/time allowance.
                now=time.monotonic()
                self.z_control.cycle_started=now-saved['elapsed']
                self.z_control.cycle_travel=saved['travel']
                self.z_control.active_track_id=(command['target_id']
                    if command.get('target_fruit_id') is not None else saved['track_id'])
                self.z_control.phase='OBSERVATION_HOLD'
                self.z_control.phase_started=now
                self.z_control.observation_hold_started=now
                self.z_control.epoch_ros=self.get_clock().now().nanoseconds/1e9
        if self.mode=='RETURN' and self.tracking_ready:
            self._prepare_return()
        elif self.mode=='COARSE':
            try:
                point=command.get('scout_target_world_m')
                if command.get('target_source')!='d435' or point is None:
                    raise ValueError('COARSE requires a locked D435 target point')
                q=self.last_measured_q
                y=self.stage_position()
                if (not self.tracking_ready or q is None or y is None or
                        self.planner is None or self.measurement_stamp is None or
                        self.get_clock().now().nanoseconds/1e9-self.measurement_stamp>
                            self.mission_cfg['patrol']['status_timeout_sec']):
                    raise ValueError('coarse alignment needs fresh initialized arm and Y measurements')
                scout=self.mission_cfg['scout_camera']
                self.coarse_goal=scout_coarse_goal(self.solver,q,y,point,self.config['target'],
                    float(scout['d405_standoff_xy_m']),float(scout['d405_height_above_target_m']))
                requested_z=self.coarse_goal['z_m']
                z_min=self.z_control.cfg['min_position_m']
                if requested_z>self.z_control.cfg['max_position_m']:
                    raise ValueError(f"coarse Z target {requested_z:.3f}m outside configured range")
                if requested_z<z_min:
                    # The coarse Z goal places the camera, so a low truss can
                    # still have fruit worth inspecting at the lowest allowed pose.
                    self.coarse_goal['z_m']=z_min
                    self.coarse_goal['camera_goal_tracking_m'][2]+=z_min-requested_z
                    self.get_logger().info(f'D435 low truss: requested coarse Z={requested_z*1000:.1f}mm; '
                        f'observe with D405 from Z={z_min*1000:.1f}mm')
                plan=self.planner.solve(self.coarse_goal['tool_x_m'],self.coarse_goal['yaw_rad'],q,
                    world_y=self.coarse_goal['tool_y_world_m'],stage_bounds=(0.,self.stage_cfg['goal_max_m']))
                if plan is None:
                    raise ValueError('D435 target coarse pose is outside arm/Y reachable workspace')
                self.coarse_goal.update(preflight_arm_y_m=float(plan['arm_y']),
                    preflight_stage_y_m=float(plan['stage_goal_m']))
                self.get_logger().info('D435 coarse preflight feasible: '
                    f"camera_goal={self.coarse_goal['camera_goal_tracking_m']} "
                    f"tool_xy=({self.coarse_goal['tool_x_m']:.3f},{self.coarse_goal['tool_y_world_m']:.3f}) "
                    f"yaw={math.degrees(self.coarse_goal['yaw_rad']):.1f}deg "
                    f"z={self.coarse_goal['z_m']:.3f}m")
            except (ValueError,KeyError,TypeError) as exc:
                self.coarse_error=str(exc)
                self.motion_issue='coarse_alignment_preflight: '+self.coarse_error
                self.stage_goal_check='unreachable'
                self.get_logger().warning(self.motion_issue)

    def _refresh_coarse_goal(self):
        if self.coarse_goal is None:
            return
        msg=PoseStamped()
        msg.header.frame_id=self.get_parameter('frame_id').value
        msg.header.stamp=self.get_clock().now().to_msg()
        msg.pose.position.x=self.coarse_goal['tool_x_m']
        msg.pose.position.y=self.coarse_goal['tool_y_world_m']
        msg.pose.position.z=self.current_z()
        yaw=self.coarse_goal['yaw_rad']
        msg.pose.orientation.z=math.sin(yaw/2.)
        msg.pose.orientation.w=math.cos(yaw/2.)
        # Feed the existing StageTracker world-goal path; its normal IK/Y
        # allocator remains the sole owner of planar arm and stage commands.
        super().goal_callback(msg)

    def _coarse_control_tick(self,now):
        timeout=float(self.mission_cfg['scout_camera']['coarse_timeout_sec'])
        if self.coarse_error is None and now-self.move_started>timeout:
            self.coarse_error=f'coarse alignment exceeded {timeout:.1f}s'
            self.motion_issue='coarse_alignment_timeout: '+self.coarse_error
            self.get_logger().warning(self.motion_issue)
        if self.coarse_error is not None:
            with self.goal_lock:
                self.latest=None
            if self.z_control.state is not None and self.z_control.state.get('busy'):
                self.z_control.backend.stop()
            super()._control_tick()
            if self.joint_recovery_handled_this_tick:
                self.arrived=False
                self.diag.update(reason='joint_limit_recovery',motion_issue=self.motion_issue)
                return
            q=self.diag.get('measured_joints')
            y,z=self.stage_position(),self.current_z()
            if q is not None and y is not None and z is not None:
                self._measure_stop(q,y,z,time.monotonic())
            self.arrived=False
            self.diag.update(reason='coarse_alignment_held',motion_issue=self.motion_issue)
            return
        self._refresh_coarse_goal()
        super()._control_tick()
        if self.joint_recovery_handled_this_tick:
            self.arrived=False
            self.diag.update(reason='joint_limit_recovery',motion_issue=None)
            return
        q=self.diag.get('measured_joints')
        y,z=self.stage_position(),self.current_z()
        state=self.z_control.state or {}
        if (self.coarse_z_move_id is None and self.stage_goal_check == 'feasible'
                and state.get('homed') and not state.get('busy')):
            speed=float(self.mission_cfg['scout_camera'].get(
                'coarse_z_speed_m_s',self.z_control.cfg['speed_m_s']))
            self.coarse_z_move_id=self.z_control.backend.move(
                self.coarse_goal['z_m'],speed)
            self.get_logger().info(f"D405 coarse height command id={self.coarse_z_move_id} "
                f"target={self.coarse_goal['z_m']:.3f}m speed={speed:.3f}m/s")
        if q is not None and y is not None and z is not None:
            self._measure_stop(q,y,z,time.monotonic())
            actual=self.diag.get('world_actual_pose')
            yaw=self.coarse_goal['yaw_rad']
            self.arrived=bool(actual is not None and
                abs(float(actual[0])-self.coarse_goal['tool_x_m'])<=self.mc['linear_arrival_m'] and
                abs(float(actual[1])-self.coarse_goal['tool_y_world_m'])<=self.mc['linear_arrival_m'] and
                abs(self.solver.wrap(float(actual[2])-yaw))<=self.mc['joint_arrival_rad'] and
                abs(z-self.coarse_goal['z_m'])<=self.mc['linear_arrival_m'] and
                self.coarse_z_move_id is not None and not state.get('busy') and
                state.get('command_id')==self.coarse_z_move_id and self.stopped)
        else:
            self.arrived=False
        if self.stage_goal_check=='unreachable':
            self.coarse_error='existing arm/Y allocator rejected the coarse pose'
            self.motion_issue='coarse_alignment_ik_unreachable'
            if state.get('busy'):
                self.z_control.backend.stop()
        self.diag.update(reason='mission_coarse_alignment',coarse_goal=self.coarse_goal,
            coarse_z_command_id=self.coarse_z_move_id,measured_joints=q,
            arrived=self.arrived,stopped=self.stopped)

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

    def _step_d405_z_search(self, q, z_state, now):
        self._hold_planar(q, 'd405_z_search')
        if not self.y_control.ready:
            raise RuntimeError('Y stage is not ready during D405 Z search')
        cfg = self.z_control.cfg
        upper = math.floor(cfg['max_position_m'] * 1000) / 1000
        z = z_state['position_m']
        if self.d405_z_move_id is None:
            if not self.stopped:
                return
            if z >= upper - .001:
                self.arrived = True
                return
            speed = self.mission_cfg['scout_camera'].get('d405_z_search_speed_m_s', .02)
            self.d405_z_move_id = self.z_control.backend.move(upper, speed)
            self.d405_z_move_started = now
            self.samples.clear()
            self.stopped = False
            self.get_logger().info(f'D405 Z search: raise from {z:.3f} to {upper:.3f} m')
        elif z_state['command_id'] == self.d405_z_move_id and not z_state['busy']:
            if abs(z - upper) > .0011:
                raise RuntimeError('D405 Z search stopped short of its upper target')
            self.arrived = self.stopped
        elif now - self.d405_z_move_started > cfg['move_timeout_sec']:
            raise RuntimeError('D405 Z search motion timeout')

    def _return_motion(self):
        return self.waypoint_motion([np.radians(self.mc['exploration_joints_deg']).tolist()],self.solver.limits,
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
            self.stop_diagnostics=dict(ready=False,blocking_conditions=['collecting_stop_window'],
                samples=len(self.samples),window_sec=now-self.samples[0][0])
            return
        values=np.array([p[1] for p in self.samples])
        gaps=np.diff([p[0] for p in self.samples])
        span=np.ptp(values,axis=0)
        blocking=[]
        max_gap=self.mc.get('stop_max_sample_gap_sec',.3)
        if gaps.max()>=max_gap:
            blocking.append('measurement_gap')
        for i in range(3):
            if span[i]>self.mc['stop_joint_span_rad']:
                blocking.append(f'q{i+1}_not_still')
        for i,name in enumerate(('y','z'),3):
            if span[i]>self.mc['stop_linear_span_m']:
                blocking.append(name+'_not_still')
        if self.y_control.state['phase']!=0 or self.y_control.state['direction']!=0:
            blocking.append('y_not_idle')
        if self.z_control.state['busy']:
            blocking.append('z_busy')
        self.stopped=not blocking
        self.stop_diagnostics=dict(ready=self.stopped,blocking_conditions=blocking,
            samples=len(self.samples),window_sec=now-self.samples[0][0],
            max_measurement_gap_sec=float(gaps.max()),joint_span_rad=span[:3].tolist(),
            max_measurement_gap_limit_sec=max_gap,
            linear_span_m=span[3:].tolist(),joint_span_limit_rad=self.mc['stop_joint_span_rad'],
            linear_span_limit_m=self.mc['stop_linear_span_m'],
            y_phase=self.y_control.state['phase'],y_direction=self.y_control.state['direction'],
            z_busy=bool(self.z_control.state['busy']))

    def hold_expired_mission(self, request, now):
        command, received = request
        token = (command['session'], command['cycle'], command['request'])
        if token != self.expired_mission_token and now-received<=self.mc['command_lease_sec']:
            return False
        if not self.backend_active or self.activation_failed:
            return True
        if not self.mission_cfg.get('recovery', {}).get('mission_lease_recovery', False):
            self._fault('mission_command_lease_expired; restart required')
            return True
        if not self.tracking_ready or self.return_z_home or self.return_y_home:
            self._fault('mission_command_lease_expired during origin initialization')
            return True
        try:
            if token != self.expired_mission_token:
                self.expired_mission_token=token
                self.motion_issue='mission_command_lease_expired'
                self.motion=None
                self.arrived=False
                self.hold_sent=False
                self.z_control.backend.stop()
                self.samples.clear()
            self.y_control.poll(now)
            self.z_control.state=self.z_control.backend.tick(now)
            q=self.backend.read_joints()
            self._hold_planar(q,self.motion_issue)
            self._measure_stop(q,self.stage_position(),self.current_z(),time.monotonic())
            self.diag['measured_joints']=list(q)
        except Exception as exc:
            self._fault('mission lease hold failed: '+str(exc))
        return True

    def _control_tick(self):
        if not hasattr(self,'boot_id'):
            return
        now=time.monotonic()
        request=self.request
        if request is None:
            self.diag['reason']='mission_start_required'
            return
        if self.hold_expired_mission(request,now):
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
        if self.mode=='COARSE':
            try:
                self._coarse_control_tick(now)
            except DynamixelFeedbackLost as exc:
                self._fault(exc)
            except Exception as exc:
                self._fault('D435 coarse alignment: '+str(exc))
            return
        if self.mode=='APPROACH' and self.motion_issue is None:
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
            z_state = self.z_control.state
            own_z_home = (
                z_state is not None and self.mode == 'RETURN' and self.return_z_home
                and self.return_z_home_id is not None
                and z_state.get('command_id') == self.return_z_home_id
                and z_state.get('busy') is True
            )
            if z_state is None or (not z_state['homed'] and not own_z_home):
                raise RuntimeError('Z state missing or not homed during owned motion')
            q=self.backend.read_joints()
            if self._joint_limit_recovery_tick(q):
                self.stopped=False
                self.arrived=False
                return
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
                    if not self.parallel_return_axes:
                        self.send_command(q)
                        self.last_command=list(q)
                        self.diag.update(reason='exploration_y_homing',measured_joints=list(q))
                        self.publish_actual(self.solver.forward_kinematics(q))
                        self.stopped=False
                        return
                else:
                    self.return_y_home=False
                    y=self.stage_position()
            if self.mode=='RETURN' and self.return_z_home:
                if self.return_z_home_id is None:
                    self.return_z_home_id=self.z_control.backend.home()
                    self.return_z_home_started=now
                    self.hold_sent=False
                    self.get_logger().info('Harvest return: start measured Z homing')
                if now-self.return_z_home_started>self.mc['return_timeout_sec']:
                    raise RuntimeError('Z homing timeout after near harvest')
                state=self.z_control.state or {}
                if state.get('fault') not in (None,'NONE',''):
                    raise RuntimeError('Z homing fault after near harvest: '+str(state.get('fault')))
                if not (state.get('homed') is True and state.get('busy') is False
                        and state.get('command_id')==self.return_z_home_id):
                    if not self.parallel_return_axes:
                        self._hold_planar(q,'return_z_homing')
                        self.publish_actual(self.solver.forward_kinematics(q))
                        self.stopped=False
                        self.diag.update(reason='return_z_homing',z_home_command_id=self.return_z_home_id,
                            z_state=state,measured_joints=list(q))
                        return
                else:
                    self.return_z_home=False
                    self.z_home_after_grab=None
                    self.return_z_home_id=None
                    self.return_z_home_started=None
                    if not self.parallel_return_axes:
                        self.move_started=now
                    self.hold_sent=False
                    self.get_logger().info('Harvest return: Z origin verified')
            if y is None and not (self.mode=='RETURN' and self.return_y_home):
                raise RuntimeError('Y reference lost during mission; restart required')
            self.publish_actual(self.solver.forward_kinematics(q))
            self.joints_pub.publish(Float64MultiArray(data=list(q)))
            if self.mode=='RETURN' and (self.return_y_home or self.return_z_home):
                self.samples.clear()
                self.stopped=False
            else:
                self._measure_stop(q,y,z,time.monotonic())
            if self.mode=='HOLD' and command.get('d405_z_search'):
                if not self.mission_cfg.get('scout_camera', {}).get('d405_z_search_enabled'):
                    raise RuntimeError('D405 Z search is disabled')
                self._step_d405_z_search(q,z_state,now)
            elif self.mode=='VIEW':
                if self.motion is None and self.view_error is None:
                    try:
                        hc=self.mission_cfg['hook_observation']
                        view=command['hook_view']
                        waypoints=orbit(self.solver,q,y,z,self.config['target'],view['centre_m'],
                            view['front_camera'],view['angle_deg'],hc)
                        self.motion=self.waypoint_motion(waypoints,self.solver.limits,
                            min(hc['view_velocity_rad_s'],self.get_parameter('max_joint_velocity_rad_s').value),
                            min(hc['view_acceleration_rad_s2'],self.get_parameter('max_joint_acceleration_rad_s2').value),
                            hc['view_segment_min_sec'],hc['view_timeout_sec'],self.mc['joint_arrival_rad'])
                    except (ValueError,KeyError) as exc:
                        self.view_error=str(exc)
                if self.view_error:
                    self._hold_planar(q,'hook_view_preflight_rejected')
                else:
                    if now-self.move_started>self.mission_cfg['hook_observation']['view_timeout_sec']:
                        raise RuntimeError('hook view measured arrival timeout')
                    if max(abs(np.asarray(self.last_command)-q))>self.get_parameter('max_following_error_rad').value:
                        raise RuntimeError('hook view following error')
                    cmd,done=self.motion.step(q,time.monotonic())
                    self.send_command(cmd)
                    self.last_command=list(cmd)
                    self.arrived=bool(done and self.stopped)
            elif self.mode=='RETURN':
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
                if not self.return_z_home and self.z_move_id is None and not self.z_control.state['busy']:
                    self.z_move_id=self.z_control.backend.move(self.mc['exploration_z_m'],self.z_control.cfg['speed_m_s'])
                self.arrived=bool(done and not self.return_y_home and not self.return_z_home
                    and abs(y-self.mc['exploration_y_m'])<=self.mc['linear_arrival_m']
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
            self._fault(exc)

    def _fault(self,reason):
        reason=str(reason)
        # These are planning/observation budgets, not hardware limit violations.
        # Hold them locally and let the supervisor skip the target or next view.
        # Unknown reasons, feedback errors and all firmware/transport faults
        # retain the inherited all-axis latch.
        soft=('Z pixel cycle timeout','Z target identity changed',
            'Z fault: z_pixel_cycle_travel_limit','Z fault: z_target_outside_configured_limits',
            'Z fault: target_identity_changed_during_z','hook view measured arrival timeout')
        enabled=self.mission_cfg.get('recovery',{}).get('enabled',True)
        if (enabled and self.tracking_ready and reason in soft and
                (self.mode=='APPROACH' or reason=='hook view measured arrival timeout' and self.mode=='VIEW')):
            try:
                self.latest=None
                self.last_visual=None
                self.y_control.hold(reason)
                self.y_control.backend.send('YSTOP')
                self.z_control.backend.stop()
                measured=self.backend.read_joints()
                self.send_command(measured)
                self.last_command=list(measured)
                self.last_velocity=[0.,0.,0.]
                self.hold_sent=True
                self.motion_issue=reason
                if self.mode=='VIEW':
                    self.view_error=reason
                self.diag.update(reason='recoverable_motion_hold',measured_joints=list(measured),detail=reason)
                self.get_logger().warning('Motion held for mission recovery: '+reason)
                return
            except Exception as exc:
                reason='failed_to_hold_recoverable_motion: '+str(exc)
        super()._fault(reason)

    def camera_tf_height(self):
        return self.mission_cfg.get('hook_observation', {}).get('camera_height_above_j3_m', .120)

    def control_tick(self):
        self.control_busy=True
        try:
            super().control_tick()
            if self.diag.get('measured_joints') is not None:
                self.last_measured_q=list(self.diag['measured_joints'])
                self.measurement_stamp=self.get_clock().now().nanoseconds/1e9
                y,z=self.stage_position(),self.current_z()
                if y is not None and z is not None:
                    matrix=camera_pose(self.solver,self.last_measured_q,y,z,self.config['target'],
                        self.camera_tf_height())
                    transform=TransformStamped()
                    transform.header.stamp=self.get_clock().now().to_msg()
                    transform.header.frame_id=self.get_parameter('frame_id').value
                    transform.child_frame_id='d405_color_optical'
                    t=transform.transform.translation
                    t.x,t.y,t.z=map(float,matrix[:3,3])
                    quat=Rotation.from_matrix(matrix[:3,:3]).as_quat()
                    r=transform.transform.rotation
                    r.x,r.y,r.z,r.w=map(float,quat)
                    self.camera_tf.sendTransform(transform)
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
        y_state = self.y_control.state or {}
        y,z=self.stage_position(),self.current_z()
        payload=dict(boot_id=self.boot_id,stamp=self.get_clock().now().nanoseconds/1e9,
            session=self.owner,cycle=None if self.request is None else self.request[0]['cycle'],
            request=None if self.applied is None else self.applied[2],mode=self.mode,
            initialized=self.tracking_ready,arrived=self.arrived,stopped=self.stopped,
            measurement_stamp=self.measurement_stamp,control_busy=self.control_busy,
            fault=getattr(self,'fault_detail',None) if self.activation_failed else None,
            joints=q,y_m=y,z_m=z,
            y_last_direction=y_state.get('last_direction', 0),
            y_reversal_remaining_sec=y_state.get('reversal_remaining_sec', 0.0),
            yaw=None if q is None else float(self.solver.forward_kinematics(q)[2]),
            control_reason=self.diag.get('reason'),compute_sec=self.diag.get('compute_sec'),
            ik_status=self.stage_goal_check,view_error=self.view_error,
            motion_issue=self.motion_issue,
            recovering_dxl_feedback=getattr(self,'dxl_interruption',None) is not None,
            y_recovery_ready=getattr(self,'y_recovery_ready',False),
            expired_mission_request=self.expired_mission_token,
            homed_y=self.y_control.state is not None and self.y_control.state['homed'],
            homed_z=self.z_control.state is not None and self.z_control.state['homed'])
        payload['exploration_ready']=bool(q is not None and y is not None and self.tracking_ready and self.stopped
            and max(abs(np.asarray(q)-np.radians(self.mc['exploration_joints_deg'])))<=self.mc['joint_arrival_rad']
            and abs(y-self.mc['exploration_y_m'])<=self.mc['linear_arrival_m']
            and abs(z-self.mc['exploration_z_m'])<=self.mc['linear_arrival_m'])
        joint_error=None if q is None else (np.asarray(q)-np.radians(self.mc['exploration_joints_deg'])).tolist()
        y_error=None if y is None else float(y-self.mc['exploration_y_m'])
        z_error=None if z is None else float(z-self.mc['exploration_z_m'])
        blocking=[]
        if not self.tracking_ready:
            blocking.append('not_initialized')
        if not self.stopped:
            blocking.append('stop_not_confirmed')
        if joint_error is None:
            blocking.append('joint_measurement_missing')
        else:
            blocking.extend(f'q{i+1}_position' for i,e in enumerate(joint_error)
                if abs(e)>self.mc['joint_arrival_rad'])
        for name,error in (('y',y_error),('z',z_error)):
            if error is None:
                blocking.append(name+'_measurement_missing')
            elif abs(error)>self.mc['linear_arrival_m']:
                blocking.append(name+'_position')
        payload['exploration_check']=dict(ready=payload['exploration_ready'],blocking_conditions=blocking,
            joint_error_rad=joint_error,y_error_m=y_error,z_error_m=z_error,
            joint_tolerance_rad=self.mc['joint_arrival_rad'],linear_tolerance_m=self.mc['linear_arrival_m'],
            stop=self.stop_diagnostics)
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
