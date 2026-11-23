"""Opt-in handover tracker. Existing tracker remains the only arm/Z I/O owner."""
import json
import math
import time
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from std_msgs.msg import String
from .arm_controller_xy_tracker import XYTracker
from .modules.joint_startup import JointStartup


class CutTracker(XYTracker):
    def __init__(self):
        self.cut_pending = None
        self.cut_active = None
        self.cut_status = dict(id=None, state='IDLE', reason='no_cut_command')
        self.cut_seen = {}
        self.cut_stop = False
        self.cut_heartbeat = 0.
        self.cut_motion = None
        self.cut_session = None
        super().__init__()
        self.cut_cfg = self.config['cutting']['motion']
        if self.get_parameter('backend').value != 'sim' and not self.config['cutting']['hardware_motion_enabled']:
            raise ValueError('hardware cutting motion is disabled')
        self.cut_sub = self.create_subscription(String, '/harvest_cut/arm_command', self.cut_callback,
            1, callback_group=self.control_group)
        self.cut_pub = self.create_publisher(String, '/harvest_cut/arm_state', 1)
        self.cut_timer = self.create_timer(.1, self.cut_publish, callback_group=self.control_group)
        self.cut_stop_sub = self.create_subscription(String, '/harvest_cut/stop',
            lambda msg: setattr(self, 'cut_stop', True), 1, callback_group=self.control_group)

    def cut_callback(self, msg):
        try:
            command = json.loads(msg.data)
            now = self.get_clock().now().nanoseconds/1e9
            if not 0 <= now-float(command['stamp']) <= .3:
                return
            if command['kind'] == 'stop':
                self.cut_stop = True
                return
            key = (str(command['session']), int(command['id']))
            identity = {k: v for k, v in command.items() if k != 'stamp'}
            if key in self.cut_seen:
                if identity != self.cut_seen[key]:
                    self.cut_stop = True
                elif self.cut_active and key == (self.cut_active['session'], self.cut_active['id']):
                    self.cut_heartbeat = time.monotonic()
                return
            if self.cut_active or self.cut_pending:
                return
            if self.harvest is None or self.harvest.state != 'HARVEST_HOLD' or self.harvest.hold_settled < 3:
                return
            if int(command['sequence']) != self.harvest.sequence or not self.harvest.ee_alive(time.monotonic()):
                return
            if command['kind'] not in ('xy', 'z'):
                return
            pose = np.asarray(command['pose'], float)
            if pose.shape != (4,) or not np.isfinite(pose).all():
                return
            if self.cut_session is not None and self.cut_session != command['session']:
                return
            self.cut_session = command['session']
            self.cut_seen[key] = identity
            self.cut_pending = command
            self.cut_heartbeat = time.monotonic()
        except (ValueError, TypeError, KeyError):
            return

    def cut_publish(self):
        self.cut_pub.publish(String(data=json.dumps(dict(self.cut_status,
            stamp=self.get_clock().now().nanoseconds/1e9), allow_nan=False)))

    def harvest_request(self, action, response):
        if action == 'hold':
            self.cut_stop = True
        if action == 'resume':
            if self.cut_active or self.cut_pending:
                response.success, response.message = False, 'cutting actuator is busy'
                return response
            self.cut_session = None
        return super().harvest_request(action, response)

    def hold_callback(self, msg, stop_z=True):
        if self.cut_active is not None:
            self.cut_stop = True
        return super().hold_callback(msg, stop_z)

    def _finish_cut_command(self, measured, state, reason):
        command = self.cut_active or self.cut_pending or {}
        self.cut_status = dict(id=command.get('id'), session=command.get('session'), state=state, reason=reason)
        self.cut_active = self.cut_pending = self.cut_motion = None
        self.harvest.hold_joints = list(measured)
        self.harvest.hold_settled = 0
        self.last_command, self.last_velocity = list(measured), [0., 0., 0.]
        self.send_command(measured)

    def step_z_tracking(self, measured, now):
        if not hasattr(self, 'cut_cfg'):
            return super().step_z_tracking(measured, now)
        if self.cut_stop:
            self.cut_stop = False
            if self.cut_active or self.cut_pending:
                self.z_control.backend.stop()
                self._finish_cut_command(measured, 'ABORTED', 'explicit_stop')
                self.harvest.freeze(measured, 'cut_aborted', now)
                return True
        if self.cut_active is None and self.cut_pending is None:
            return super().step_z_tracking(measured, now)
        z = self.z_control
        state = z.backend.tick(now)
        z.state = state
        self.z_hold_command = None
        if not state or not state['homed'] or state.get('fault', 'NONE') != 'NONE':
            raise RuntimeError('cutting requires fresh, homed Z state')
        if self.cut_active is None:
            self.cut_active, self.cut_pending = self.cut_pending, None
            cmd = self.cut_active
            goal = np.asarray(cmd['pose'], float)
            xy = self.solver.forward_kinematics(measured)
            self.cut_origin = np.r_[xy[:2], state['position_m'], xy[2]]
            self.cut_hold = list(measured)
            self.cut_started = now
            self.cut_z_id = None
            self.cut_settle = None
            self.cut_status = dict(id=cmd['id'], session=cmd['session'], state='MOVING', reason=cmd['kind'])
            delta = goal-self.cut_origin
            cap = self.cut_cfg['align_step_m']+1e-6
            if np.linalg.norm(delta[:3]) > cap or abs(self.solver.wrap(delta[3])) > self.cut_cfg['yaw_tolerance_rad']:
                raise ValueError('cut command exceeds bounded translation or changes fixed yaw')
            if cmd['kind'] == 'z':
                if np.linalg.norm(delta[:2]) > 1e-7 or not z.cfg['min_position_m'] <= goal[2] <= z.cfg['max_position_m']:
                    raise ValueError('invalid cutting Z-only target')
                if state['busy']:
                    raise RuntimeError('Z already moving')
                self.cut_z_id = z.backend.move(float(goal[2]), self.cut_cfg['speed_m_s'])
            else:
                if abs(delta[2]) > 1e-7 or state['busy']:
                    raise ValueError('XY cutting motion cannot change/move Z')
                solution = self.solver.solve([goal[0], goal[1], goal[3]], measured)
                if not solution.success:
                    self._finish_cut_command(measured, 'REJECTED', 'IK:'+solution.reason)
                    return True
                # Quintic joint interpolation follows this same geometric curve.
                # Check its whole FK tube, not only the final IK point.
                for u in np.linspace(0, 1, 33):
                    q = np.asarray(measured)*(1-u)+solution.joints*u
                    actual = self.solver.forward_kinematics(q)
                    line = self.cut_origin[:2]*(1-u)+goal[:2]*u
                    if np.linalg.norm(actual[:2]-line) > self.cut_cfg['max_joint_path_deviation_m']:
                        self._finish_cut_command(measured, 'REJECTED', 'joint_path_leaves_checked_cartesian_tube')
                        return True
                    if abs(self.solver.wrap(actual[2]-goal[3])) > self.cut_cfg['yaw_tolerance_rad']:
                        self._finish_cut_command(measured, 'REJECTED', 'joint_path_changes_fixed_yaw')
                        return True
                self.cut_motion = JointStartup([solution.joints], self.solver.limits,
                    self.cut_cfg['joint_speed_rad_s'], self.cut_cfg['joint_acceleration_rad_s2'],
                    .3, self.cut_cfg['command_timeout_sec'], .002)
        cmd = self.cut_active
        if now-self.cut_heartbeat > self.cut_cfg['lease_timeout_sec'] or not self.harvest.ee_alive(now):
            z.backend.stop()
            self._finish_cut_command(measured, 'ABORTED', 'cut_owner_lease_lost')
            self.harvest.freeze(measured, 'cut_owner_lost', now)
            return True
        if now-self.cut_started > self.cut_cfg['command_timeout_sec']:
            raise TimeoutError('cut motion timeout')
        if self.harvest.pending == 'hold' or self.harvest.state != 'HARVEST_HOLD':
            self.cut_stop = True
            return True
        if max(abs(np.asarray(self.last_command)-measured)) > self.get_parameter('max_following_error_rad').value:
            raise RuntimeError('cut joint following error')
        done = False
        if cmd['kind'] == 'z':
            if max(abs(np.asarray(self.cut_hold)-measured)) > z.cfg['xy_stop_position_tolerance_rad']:
                raise RuntimeError('XY moved during cutting Z operation')
            self.send_command(self.cut_hold)
            self.last_command = self.cut_hold
            arrived = (state['command_id'] == self.cut_z_id and not state['busy']
                       and abs(state['position_m']-cmd['pose'][2]) <= self.cut_cfg['z_tolerance_m'])
            if arrived:
                self.cut_settle = now if self.cut_settle is None else self.cut_settle
                done = now-self.cut_settle >= self.cut_cfg['settle_sec']
            else:
                self.cut_settle = None
        else:
            command, done = self.cut_motion.step(measured, now)
            self.send_command(command)
            self.last_command = command
        if done:
            self._finish_cut_command(measured, 'DONE', 'measured_completion')
        self.diag['cut'] = self.cut_status
        actual = self.solver.forward_kinematics(measured)
        sent = self.solver.forward_kinematics(self.last_command)
        self.diag.update(reason='cut_'+cmd['kind'], cut_target_pose=list(cmd['pose']),
            measured_yaw_error=self.solver.wrap(cmd['pose'][3]-actual[2]),
            commanded_yaw_error=self.solver.wrap(cmd['pose'][3]-sent[2]))
        return True


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=2)
    try:
        node = CutTracker()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown(timeout_sec=2.)
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
