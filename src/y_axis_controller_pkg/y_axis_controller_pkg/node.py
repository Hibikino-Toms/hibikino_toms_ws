"""One node per executable: production controller or standalone keyboard check."""
import json
import math
import os
from pathlib import Path
import select
import sys
import termios
import time
import tty

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from .backend import load_config, SerialBackend, SimulatedBackend


PHASES = ('IDLE', 'POSITION', 'JOG', 'HOME', 'STOPPING')


class YAxisNode(Node):
    def __init__(self, commissioning=False):
        super().__init__('y_axis_check' if commissioning else 'y_axis_controller')
        default = str(Path(get_package_share_directory('y_axis_controller_pkg'))/'config/y_axis.yaml')
        self.declare_parameter('config_file', default)
        self.declare_parameter('backend', 'sim')
        self.cfg = load_config(self.get_parameter('config_file').value)
        kind = self.get_parameter('backend').value
        if kind not in ('sim', 'serial'):
            raise ValueError('backend must be sim or serial')
        self.io = SerialBackend(self.cfg) if kind == 'serial' else SimulatedBackend(self.cfg)
        self.state = None
        self.latest = None
        self.pending = None
        self.fault = None
        self.transport_failed = False
        self.clear_requested = False
        self.goal_sent = False
        self.command_id = 0
        self.rejected = 0
        self.reject_reason = None
        self.previous = None
        self.velocity = None
        self.pulse_previous = None
        self.pulse_speed = None
        self.commissioning = commissioning
        self.last_display = 0.
        self.quit_requested = False
        self.terminal = None
        self.terminal_settings = None
        self.owns_terminal = False
        self.last_tick = None
        self.last_metrics = time.monotonic()
        self.periods, self.compute_times = [], []
        self.overruns = 0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.goal_sub = self.create_subscription(PointStamped, '/y_axis/goal', self.goal_callback, qos)
        self.state_pub = self.create_publisher(String, '/y_axis/state', 10)
        self.actual_pub = self.create_publisher(PointStamped, '/y_axis/actual', 10)
        self.joints_pub = self.create_publisher(JointState, '/y_axis/joint_states', 10)
        self.reached_pub = self.create_publisher(Bool, '/y_axis/reached', 1)
        self.enable_service = self.create_service(SetBool, '/y_axis/enable', self.enable_callback)
        self.action_services = [self.create_service(Trigger, '/y_axis/'+action,
            lambda req, res, action=action: self.action_callback(action, res))
            for action in ('stop', 'home', 'jog_positive', 'jog_negative', 'clear_fault')]
        if commissioning:
            self.open_terminal()
        self.timer = self.create_timer(1./self.cfg['control_rate_hz'], self.tick)
        self.get_logger().info(
            f'Y stage backend={kind}, serial={self.cfg["serial_number"]}, DISABLED on startup; '
            f'range=0..{self.cfg["goal_max_m"]*1000:.2f}mm (450mm stroke, upper coast margin). '
            'Position is a single-channel SPEED estimate; speed is set at the driver.')

    def fresh_state(self):
        return (self.state is not None and
                time.monotonic()-self.state['received'] <= self.cfg['communication_timeout_sec'])

    def goal_callback(self, msg):
        """Validate/replace a single latest goal; never waits or accesses serial."""
        now_ros = self.get_clock().now().nanoseconds/1e9
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        p = msg.point
        reason = None
        if msg.header.frame_id != self.cfg['frame_id']:
            reason = 'wrong_frame_id'
        elif not all(math.isfinite(v) for v in (p.x, p.y, p.z)) or abs(p.x) > 1e-9 or abs(p.z) > 1e-9:
            reason = 'only_finite_Y_position_supported'
        elif not stamp or not -self.cfg['goal_future_tolerance_sec'] <= now_ros-stamp <= self.cfg['goal_timeout_sec']:
            reason = 'stale_zero_or_future_stamp'
        elif not 0 <= p.y <= self.cfg['goal_max_m']:
            reason = 'target_outside_operating_range'
        elif (self.transport_failed or self.fault or self.pending is not None or not self.fresh_state() or
              not self.state['enabled'] or not self.state['homed'] or self.state['phase'] in (2, 3)):
            reason = 'requires_enabled_homed_idle_or_position_mode'
        elif self.latest is not None and stamp <= self.latest[2]:
            reason = 'old_or_duplicate_goal'
        if reason:
            self.rejected += 1
            self.reject_reason = reason
            return
        self.latest = (round(p.y/self.cfg['m_per_pulse']), time.monotonic(), stamp)

    def queue(self, action):
        if action in ('stop', 'disable'):
            self.latest = None
            self.pending = 'disable'
            return True, 'Stop/disable accepted; wait for fresh state enabled=false and IDLE'
        if self.transport_failed:
            return False, 'Transport failed; stop hardware and restart node after resolving the cause'
        if self.pending is not None or not self.fresh_state() or not self.io.configured:
            return False, 'Pending command or firmware not ready'
        state = self.state
        if state['phase'] != 0:
            return False, 'Axis must be IDLE after measured pulse settling'
        if action == 'clear_fault':
            self.pending = action
            self.latest = None
            return True, 'Fault clear requested; outputs remain disabled'
        if self.fault or state['fault'] != 'NONE':
            return False, 'Fault latched; clear_fault after resolving the cause'
        if action != 'enable' and not state['enabled']:
            return False, 'Enable first; enabling does not start movement'
        if action in ('home', 'jog_negative') and state['limit_active']:
            return False, 'Lower limit active; verify wiring then use bounded jog_positive to release it'
        if action in ('home', 'jog_positive', 'jog_negative') and (self.latest is not None or self.goal_sent):
            return False, 'Stop position tracking before switching to home or jog'
        direction = {'home': -1, 'jog_negative': -1, 'jog_positive': 1}.get(action)
        if (direction is not None and state['last_direction'] and direction != state['last_direction'] and
                state['reversal_remaining_sec'] > 0):
            return False, f'Opposite direction requires {state["reversal_remaining_sec"]:.1f}s more rest; command not queued'
        if action == 'jog_positive' and state['homed'] and state['position_pulses'] >= self.cfg['max_pulses']-self.cfg['margin_pulses']:
            return False, 'At upper software margin'
        self.latest = None
        self.pending = action
        return True, action+' accepted; response is not movement completion'

    def enable_callback(self, request, response):
        response.success, response.message = self.queue('enable' if request.data else 'disable')
        return response

    def action_callback(self, action, response):
        response.success, response.message = self.queue(action)
        return response

    def open_terminal(self):
        self.terminal = sys.stdin
        if not self.terminal.isatty():
            try:
                self.terminal = open('/dev/tty', 'rb', buffering=0)
                self.owns_terminal = True
            except OSError:
                self.terminal = None
                self.get_logger().warning('No terminal; use /y_axis services and /y_axis/state')
                return
        self.terminal_settings = termios.tcgetattr(self.terminal.fileno())
        tty.setcbreak(self.terminal.fileno())
        self.get_logger().info('Keys: e=enable, d/Space=stop+disable, h=home, '
            'w=short +Y jog, s=short -Y jog, c=clear fault (stays disabled), q=quit. '
            'No motion before e and an explicit jog/home/goal.')

    def keyboard(self):
        if self.terminal is None or not select.select([self.terminal], [], [], 0)[0]:
            return
        key = os.read(self.terminal.fileno(), 1).decode('ascii', errors='ignore').lower()
        if key == 'q':
            self.pending = 'disable'
            self.quit_requested = True
        else:
            action = {'e': 'enable', 'd': 'stop', ' ': 'stop', 'h': 'home',
                      'w': 'jog_positive', 's': 'jog_negative', 'c': 'clear_fault'}.get(key)
            if action:
                ok, message = self.queue(action)
                # Humble caches the severity per logging call site.
                if ok:
                    self.get_logger().info(message)
                else:
                    self.get_logger().warning(message)

    def tick(self):
        started = time.monotonic()
        if self.last_tick is not None:
            self.periods.append(started-self.last_tick)
            self.periods = self.periods[-600:]
        self.last_tick = started
        self.keyboard()
        try:
            if not self.transport_failed:
                self.state = self.io.tick(started)
                if self.state is not None:
                    if self.state['fault'] != 'NONE':
                        self.fault = self.state['fault']
                        self.latest = None
                    elif self.clear_requested and not self.state['enabled']:
                        self.clear_requested = False
                        self.fault = None
                    if self.pending is not None:
                        action, self.pending = self.pending, None
                        self.command_id = self.command_id % 2147483646+1
                        command = {'enable': 'YARM', 'disable': 'YDISARM', 'clear_fault': 'YCLEAR',
                            'home': f'YHOME,{self.command_id}',
                            'jog_positive': f'YJOG,{self.command_id},1,{round(self.cfg["jog_duration_sec"]*1000)}',
                            'jog_negative': f'YJOG,{self.command_id},-1,{round(self.cfg["jog_duration_sec"]*1000)}'}[action]
                        self.io.send(command)
                        self.clear_requested = action == 'clear_fault'
                        self.goal_sent = False
                    goal = self.latest
                    now = time.monotonic()
                    ros_now = self.get_clock().now().nanoseconds/1e9
                    fresh = (goal is not None and 0 <= now-goal[1] <= self.cfg['goal_timeout_sec'] and
                             -self.cfg['goal_future_tolerance_sec'] <= ros_now-goal[2] <= self.cfg['goal_timeout_sec'])
                    if fresh and not self.fault and self.state['enabled'] and self.state['homed']:
                        self.command_id = self.command_id % 2147483646+1
                        self.io.send(f'YGOAL,{self.command_id},{goal[0]}')
                        self.goal_sent = True
                    elif self.goal_sent:
                        self.io.send('YSTOP')
                        self.goal_sent = False
                        self.latest = None
        except Exception as exc:
            self.transport_failed = True
            self.fault = str(exc)
            self.latest = None
            try:
                self.io.close()
            except Exception:
                pass
            self.get_logger().error(f'Y transport fault latched; restart required: {exc}')
        elapsed = time.monotonic()-started
        self.compute_times.append(elapsed)
        self.compute_times = self.compute_times[-600:]
        self.overruns += int(elapsed > 1/self.cfg['control_rate_hz'])
        self.publish(elapsed)
        if started-self.last_metrics >= 5.:
            self.last_metrics = started
            self.get_logger().info(f'Y metrics compute={elapsed*1000:.2f}ms '
                f'period_avg={sum(self.periods)/max(1,len(self.periods))*1000:.2f}ms overruns={self.overruns}; '
                f'state={None if self.state is None else PHASES[self.state["phase"]]} fault={self.fault}')

    def publish(self, compute):
        now = time.monotonic()
        payload = dict(stamp=self.get_clock().now().nanoseconds/1e9,
            configured=self.io.configured, fault=self.fault, rejected=self.rejected,
            last_rejection=self.reject_reason, position_source='single_channel_speed_command_direction_estimate',
            m_per_pulse=self.cfg['m_per_pulse'], compute_sec=compute,
            period_sec=self.periods[-1] if self.periods else None,
            compute_max_sec=max(self.compute_times, default=0.), overruns=self.overruns,
            goal_age_sec=None if self.latest is None else now-self.latest[1],
            target_m=None if self.latest is None else self.latest[0]*self.cfg['m_per_pulse'])
        reached = False
        state = self.state
        if state is not None:
            valid = self.fresh_state() and state['homed'] and not self.fault
            position = state['position_pulses']*self.cfg['m_per_pulse']
            self.velocity = None
            if self.pulse_previous is not None and state['received'] > self.pulse_previous[1]:
                self.pulse_speed = ((state['pulses']-self.pulse_previous[0]) % 4294967296)/(
                    state['received']-self.pulse_previous[1])
            self.pulse_previous = (state['pulses'], state['received'])
            if valid:
                if self.previous is not None and state['received'] > self.previous[1]:
                    self.velocity = (position-self.previous[0])/(state['received']-self.previous[1])
                self.previous = (position, state['received'])
                actual = PointStamped()
                actual.header.stamp = self.get_clock().now().to_msg()
                actual.header.frame_id = self.cfg['frame_id']
                actual.point.y = position
                self.actual_pub.publish(actual)
                joint = JointState()
                joint.header = actual.header
                joint.name, joint.position = [self.cfg['joint_name']], [position]
                if self.velocity is not None:
                    joint.velocity = [self.velocity]
                self.joints_pub.publish(joint)
            else:
                self.previous = None
            reached = bool(valid and self.latest is not None and state['phase'] == 0 and
                0 <= now-self.latest[1] <= self.cfg['goal_timeout_sec'] and
                state['target_pulses'] == self.latest[0] and
                abs(state['position_pulses']-self.latest[0]) <= self.cfg['tolerance_pulses'])
            payload.update(state, phase=PHASES[state['phase']], position_valid=valid,
                position_m=position if valid else None, velocity_m_s=self.velocity,
                state_age_sec=now-state['received'], reached=reached,
                speed_pulses_per_sec=self.pulse_speed,
                estimated_motor_rpm=None if self.pulse_speed is None else
                    self.pulse_speed*60/self.cfg['motor_pulses_per_revolution'])
            if self.commissioning and now-self.last_display >= .5:
                self.last_display = now
                shown = f'{position*1000:.2f}mm' if valid else 'UNREFERENCED'
                self.get_logger().info(f'Y={shown} pulses={state["pulses"]} '
                    f'limit={state["limit_active"]} enabled={state["enabled"]} '
                    f'phase={PHASES[state["phase"]]} reason={state["reason"]} fault={self.fault}')
        self.state_pub.publish(String(data=json.dumps(payload, allow_nan=False)))
        self.reached_pub.publish(Bool(data=reached))

    def destroy_node(self):
        try:
            self.io.close()
        finally:
            if self.terminal_settings is not None:
                termios.tcsetattr(self.terminal.fileno(), termios.TCSADRAIN, self.terminal_settings)
            if self.owns_terminal:
                self.terminal.close()
            super().destroy_node()


def run(commissioning, args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = YAxisNode(commissioning)
        while rclpy.ok() and not node.quit_requested:
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    run(False, args)


def check_main(args=None):
    run(True, args)
