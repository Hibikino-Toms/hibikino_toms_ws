"""Alternative XY tracker: X by the arm, Y by the base stage, concurrent Z.

Keeps /arm_xy/actual in moving arm_base. Visual goals/poses use tracking_base,
whose Y origin is the Y stage lower limit. No EE node is started in this mode.
"""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from std_msgs.msg import Bool, Float64MultiArray, String
from std_srvs.srv import Trigger

from .arm_controller_xy_tracker import XYTracker
from .modules.stage_tracking import ConcurrentPixelZ, LateralArmPlanner, YStageCoordinator
from y_axis_controller_pkg.backend import validate_config, SerialBackend, SimulatedBackend


class StageTracker(XYTracker):
    def __init__(self):
        super().__init__()
        if self.harvest is not None or self.require_ee_ready:
            raise ValueError('Stage tracking omits the EE cycle; disable harvest_cycle_enabled and require_ee_ready')
        if not self.z_enabled:
            raise ValueError('Stage tracking requires z_tracking_enabled=true')
        self.stage_cfg = validate_config(self.config['y_stage_tracking'])
        name = str(self.get_parameter('backend').value or self.config.get('backend','sim'))
        make_y = lambda: SimulatedBackend(self.stage_cfg) if name == 'sim' else SerialBackend(self.stage_cfg)
        if self.get_parameter('defer_hardware_open').value:
            from .modules.lazy_backend import LazyBackend
            y_backend = LazyBackend(make_y)
        else:
            y_backend = make_y()
        self.y_control = YStageCoordinator(y_backend, self.stage_cfg, self.startup_mode == 'configured')
        previous = self.z_control
        self.z_control = ConcurrentPixelZ(previous.cfg, previous.backend)
        self.z_control.home_pending = previous.home_pending
        self.planner = None
        self.hard_stop_requested = False
        self.world_actual_pub = self.create_publisher(PoseStamped, '/arm_xy/world_actual', 10)
        self.y_state_pub = self.create_publisher(String, '/arm_xy/y/state', 10)
        self.y_actual_pub = self.create_publisher(PointStamped, '/y_axis/actual', 10)
        self.stage_state_pub = self.create_publisher(String, '/arm_xy/stage_diagnostics', 10)
        self.all_stop_service = self.create_service(Trigger, '/arm_xy/stop', self.stop_all_callback,
            callback_group=self.goal_group)
        self.y_home_service = self.create_service(Trigger, '/arm_xy/y/home', self.y_home_callback,
            callback_group=self.goal_group)
        self.last_stage_log = -math.inf
        self.stage_goal_check = None
        self.get_logger().info('Stage allocation: arm X; Y stage depth; simultaneous pixel Z. '
                               'EE cycle disabled; world goals use tracking_base.')

    def stop_all_callback(self, req, response):
        self.hard_stop_requested = True
        response.success, response.message = True, 'All-axis stop requested; restart required, torque stays on'
        return response

    def y_home_callback(self, req, response):
        response.success = not self.tracking_ready and not self.activation_failed
        response.message = 'Y homing requested' if response.success else 'Stop tracking before homing'
        if response.success:
            self.y_control.automatic_home = True
        return response

    def goal_callback(self, msg):
        # Z is independently corrected from pixels. The capture-time Z in a
        # visual goal is not an absolute motion request, and may be a few mm old.
        if not getattr(self, 'y_control', None) or not self.y_control.ready:
            return
        if not math.isfinite(msg.pose.position.z):
            self.rejected += 1
            return
        import copy
        planar = copy.deepcopy(msg)
        planar.pose.position.z = self.current_z()
        super().goal_callback(planar)

    def hold_callback(self, msg, stop_z=True):
        if stop_z:
            self.hard_stop_requested = True
        else:
            super().hold_callback(msg, stop_z=False)

    def stage_position(self):
        state = self.y_control.state
        if state is None or not state['homed']:
            return None
        return state['position_pulses']*self.stage_cfg['m_per_pulse']

    def publish_actual(self, pose):
        # Preserve the original local-arm topic, independent of the world goal frame.
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.config['target']['frame_id']
        msg.pose.position.x, msg.pose.position.y = map(float, pose[:2])
        msg.pose.position.z = self.current_z()
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(pose[2]/2), math.cos(pose[2]/2)
        self.actual_pub.publish(msg)
        stage = self.stage_position()
        if stage is None:
            return
        msg.header.frame_id = self.get_parameter('frame_id').value
        msg.pose.position.y += stage
        self.world_actual_pub.publish(msg)
        actual = PointStamped()
        actual.header.stamp = msg.header.stamp
        actual.header.frame_id = self.stage_cfg['frame_id']
        actual.point.y = float(stage)
        self.y_actual_pub.publish(actual)

    def _fault(self, reason):
        self.activation_failed = True
        self.fault_detail = str(reason)
        self.tracking_ready = False
        self.y_control.phase, self.y_control.reason = 'FAULT', str(reason)
        self.y_control.goal_m, self.y_control.goal_active = None, False
        self.diag.update(reason='all_axis_fault', detail=str(reason))
        self.ready_pub.publish(Bool(data=False))
        for stop in (lambda: self.y_control.backend.send('YDISARM'),
                     lambda: self.z_control.fail(str(reason)),
                     lambda: self.send_command(self.backend.read_joints()) if self.backend_active else None):
            try:
                stop()
            except Exception:
                pass
        self.get_logger().error('All-axis fault latched; restart required: '+str(reason))

    def control_tick(self):
        # Parent publishes the final compute/period diagnostics. Keep Y state
        # visible even after a fault latches; no new motion commands follow it.
        super().control_tick()
        if rclpy.ok() and hasattr(self, 'y_control'):
            data = self.y_control.diagnostics(self.get_clock().now().nanoseconds/1e9)
            self.y_state_pub.publish(String(data=json.dumps(data,allow_nan=False)))
            self.stage_state_pub.publish(String(data=json.dumps(self.diag,allow_nan=False)))

    def _hold_planar(self, measured, reason):
        self.y_control.hold(reason)
        self._hold_arm_joints(measured, reason)

    def _hold_arm_joints(self, measured, reason):
        if not self.hold_sent:
            self.send_command(measured)
            self.last_command = list(measured)
            self.hold_sent = True
        self.last_velocity = [0.,0.,0.]
        self.diag['reason'] = reason

    def _control_tick(self):
        start = time.monotonic()
        if self.activation_failed:
            try:
                self.y_control.state = self.y_control.backend.tick(start)
            except Exception:
                pass
            self.diag.update(reason='fault_latched', detail=self.fault_detail)
            return
        try:
            if self.hard_stop_requested:
                raise RuntimeError('operator_all_axis_stop')
            # A second Y node would be a conflicting owner even before a serial
            # lock fails. Existing legacy arm conflicts are checked as well.
            active = {name for name, _ in self.get_service_names_and_types()}
            conflicts = active & (set(self.get_parameter('control_conflict_services').value) | {'/y_axis/enable'})
            if conflicts:
                raise RuntimeError('competing controller: '+','.join(sorted(conflicts)))
            self.y_control.poll(start)
            if not self.tracking_ready:
                # Establish both linear origins while holding the measured arm.
                if not self.backend_active:
                    ids = self.backend.activate()
                    measured = self.backend.read_joints()
                    self.backend_active = True
                    self.get_logger().info('Backend hold activated: '+str(ids))
                else:
                    measured = self.backend.read_joints()
                if self._joint_limit_recovery_tick(measured):
                    self.diag['reason'] = 'joint_limit_recovery'
                    return
                if self.last_command is None:
                    self.send_command(measured)
                    self.last_command = list(measured)
                y_ready = self.y_control.startup(time.monotonic())
                if not y_ready:
                    self.step_z_tracking(measured, start)
                    self.publish_actual(self.solver.forward_kinematics(measured))
                    self.diag['reason'] = 'initializing_linear_origins'
                    return
                super()._control_tick()
                if self.tracking_ready:
                    preferred = (self.solver.forward_kinematics(np.radians(
                        self.config['startup']['demo_joints_deg']))[1] if self.startup_mode == 'configured'
                        else self.solver.forward_kinematics(measured)[1])
                    self.planner = LateralArmPlanner(self.solver, self.stage_cfg, preferred)
                    self.z_control.parallel_active = True
                    self.get_logger().info(f'Parallel tracking ready: arm Y preference={preferred:.4f}m; '
                        f'Y stage={self.stage_position():.4f}m; Z={self.current_z():.4f}m')
                return
            with self.io_lock:
                if self.previous_tick is not None:
                    self.periods.append(start-self.previous_tick)
                    self.periods = self.periods[-600:]
                    self.over_100ms += int(start-self.previous_tick > .1)
                self.previous_tick = start
                measured = self.backend.read_joints()
                if self._joint_limit_recovery_tick(measured):
                    self.last_tick = start
                    return
                actual = self.solver.forward_kinematics(measured)
                now, ros_now = time.monotonic(), self.get_clock().now().nanoseconds/1e9
                with self.goal_lock:
                    self.z_control.step_parallel(now, ros_now, measured)
                    goal = self.latest
                if self.z_control.phase == 'FAULT':
                    raise RuntimeError('Z fault: '+self.z_control.reason)
                self.publish_actual(actual)
                self.joints_pub.publish(Float64MultiArray(data=list(measured)))
                world_actual = actual.copy()
                world_actual[1] += self.stage_position()
                self.diag.update(actual_pose=actual.tolist(), world_actual_pose=world_actual.tolist(),
                    measured_joints=list(measured), axis_allocation={'X':'arm','Y':'stage','Z':'lift'},
                    arm_preferred_y_m=self.planner.preferred_y, simultaneous_xyz=True)
                fresh = (goal is not None and 0 <= now-goal[3] <= self.get_parameter('goal_timeout_sec').value
                         and -.05 <= ros_now-goal[4] <= self.get_parameter('goal_timeout_sec').value)
                if not fresh:
                    self._hold_planar(measured, 'observation_hold' if self.hold_requested else 'goal_timeout')
                    self.last_tick = start
                    return
                self.diag.update(world_goal_pose=list(goal[:3]), goal_age_sec=ros_now-goal[4])
                plan = self.planner.solve(goal[0], goal[2], measured,
                    world_y=goal[1], stage_bounds=(0.,self.stage_cfg['goal_max_m']))
                if plan is None:
                    self._hold_planar(measured, 'arm_lateral_or_stage_limit_hold')
                    self.z_control.request_observation_hold('unreachable_planar_allocation')
                    self.stage_goal_check = 'unreachable'
                    return
                if max(abs(np.asarray(self.last_command)-measured)) > self.get_parameter('max_following_error_rad').value:
                    raise RuntimeError('joint following error exceeds configured bound')
                dt = min(.15,max(.001,start-self.last_tick))
                command, velocity = self.tracking_step(self.last_command,self.last_velocity,plan['joints'],goal[2],
                    self.solver.limits,dt,self.get_parameter('max_joint_velocity_rad_s').value,
                    self.get_parameter('max_joint_acceleration_rad_s2').value)
                command_pose = self.solver.forward_kinematics(command)
                # The final arm Y is chosen solely for lateral reach. Its short
                # interpolation deviations are compensated by the stage goal.
                stage_goal = goal[1]-command_pose[1]
                if not 0 <= stage_goal <= self.stage_cfg['goal_max_m']:
                    self._hold_planar(measured,'stage_intermediate_limit_hold')
                    return
                self.send_command(command)
                self.y_control.command(float(stage_goal),time.monotonic())
                self.last_command, self.last_velocity = command, velocity
                self.hold_sent = self.hold_requested = False
                self.stage_goal_check = 'feasible'
                self.diag.update(reason='tracking',ik_reason='analytic_lateral',ik_joints=plan['joints'].tolist(),
                    goal_pose=[goal[0],plan['arm_y'],goal[2]], arm_y_adjustment_m=plan['arm_y_adjustment_m'],
                    stage_goal_m=stage_goal, commanded_yaw_error=self.solver.wrap(goal[2]-command_pose[2]),
                    measured_yaw_error=self.solver.wrap(goal[2]-actual[2]),
                    reserve_to_limits_rad=np.minimum(measured-self.solver.limits[:,0],self.solver.limits[:,1]-measured).tolist())
                self.error_pub.publish(Float64MultiArray(data=[goal[0]-world_actual[0],goal[1]-world_actual[1],
                    self.solver.wrap(goal[2]-actual[2]),0.]))
                self.last_tick = start
        except Exception as exc:
            if not self.activation_failed:
                self._fault(exc)
        finally:
            if hasattr(self,'y_control'):
                stamp = self.get_clock().now().nanoseconds/1e9
                data = self.y_control.diagnostics(stamp)
                self.diag['y_stage'] = data
                if start-self.last_stage_log > 5:
                    self.last_stage_log = start
                    self.get_logger().info(f'Stage tracking: {self.diag.get("reason")} '
                        f'Y={data["position_m"]} target={data["goal_m"]} '
                        f'Z={self.current_z():.3f}m phase={self.z_control.phase}')

    def destroy_node(self):
        try:
            self.y_control.backend.close()
        finally:
            # Request measured arm hold before shutting down communication; no torque OFF.
            try:
                if self.backend_active:
                    self.backend.send_joints(self.backend.read_joints())
            except Exception:
                pass
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = StageTracker()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
