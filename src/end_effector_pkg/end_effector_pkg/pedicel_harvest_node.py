"""Single-fruit cutting coordinator and sole EE port owner.

Reuses the existing homing, raw-sensor/PWM and servo direction controllers.
The old automatic sequence is never run in this node.
"""
import json
import math
import time
import uuid
from pathlib import Path
import yaml
import rclpy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from .auto_harvest_node import AutoHarvestNode


class PedicelHarvest(AutoHarvestNode):
    def __init__(self):
        super().__init__()
        self.timer.cancel()
        with open(self.get_parameter('config_file').value, encoding='utf-8') as f:
            root = yaml.safe_load(f)
        self.cut = root['cutting']
        self.motion = self.cut['motion']
        self.settings['sensor_timeout_sec'] = min(self.settings['sensor_timeout_sec'],
            self.cut['perception']['ee_feedback_max_age_sec'])
        if self.get_parameter('backend').value != 'sim' and not self.cut['hardware_motion_enabled']:
            raise ValueError('hardware cutting is disabled')
        self.settings['target_tolerance']['enc4'] = self.motion['rail_tolerance_counts']
        self.settings['pwm']['min']['enc4'] = self.motion['rail_pwm']
        self.settings['pwm']['max']['enc4'] = self.motion['rail_pwm']
        self.session = uuid.uuid4().hex
        self.command_id = 0
        self.arm_command = None
        self.arm_result = None
        self.scene = None
        self.scene_received = None
        self.eligible_sequence = None
        self.consumed = set()
        self.identity = None
        self.phase = 'INITIALIZING'
        self.cycle_start = None
        self.phase_start = time.monotonic()
        self.motion_done = False
        self.entry_started = False
        self.blade_closed = False
        self.pedicel_severed = None
        self.fruit_fallen = None
        self.cut_result = None
        self.alignment_steps = 0
        self.alignment_travel = 0.
        self.reobservations = 0
        self.last_observation_stamp = -1.
        self.path = []
        self.current_action = None
        self.arm_after = 'ALIGN'
        self.stop_requested = False
        self.received_telemetry = False
        self.result_pub = self.create_publisher(String, '/harvest_cut/result', 10)
        self.cut_state_pub = self.create_publisher(String, '/harvest_cut/state', 1)
        self.arm_cmd_pub = self.create_publisher(String, '/harvest_cut/arm_command', 1)
        self.intent_pub = self.create_publisher(String, '/harvest_cut/intent', 1)
        self.select_pub = self.create_publisher(String, '/harvest_cut/select', 1)
        self.scene_sub = self.create_subscription(String, '/harvest_cut/scene', self._scene, 1)
        self.arm_result_sub = self.create_subscription(String, '/harvest_cut/arm_state', self._arm_result, 1)
        self.stop_sub = self.create_subscription(String, '/harvest_cut/stop', lambda msg: setattr(self, 'stop_requested', True), 1)
        self.start_service = self.create_service(Trigger, '/harvest_cut/start', self._start)
        self.stop_service = self.create_service(Trigger, '/harvest_cut/abort', self._stop_service)
        self.timer = self.create_timer(1./self.settings['control_rate_hz'], self._tick)

    def _arm_state_callback(self, msg):
        try:
            d = json.loads(msg.data)
            if abs(self.get_clock().now().nanoseconds/1e9-float(d['stamp'])) > .5:
                return
            d['received'] = time.monotonic()
            if self.arm_status is not None and d['sequence'] < self.arm_status['sequence']:
                return
            self.arm_status = d
        except (ValueError, TypeError, KeyError):
            pass

    def _scene(self, msg):
        try:
            data = json.loads(msg.data)
            if data['schema'] != 'pedicel_scene/v1' or not math.isfinite(data['stamp']):
                return
            if self.scene is None or data['epoch'] != self.scene['epoch'] or data['stamp'] > self.scene['stamp']:
                self.scene, self.scene_received = data, time.monotonic()
        except (ValueError, KeyError, TypeError):
            pass

    def _arm_result(self, msg):
        try:
            d = json.loads(msg.data)
            if d.get('session') == self.session:
                self.arm_result = d
        except (ValueError, TypeError):
            pass

    def _fresh_scene(self):
        if self.scene is None:
            return None
        age = self.get_clock().now().nanoseconds/1e9-self.scene['stamp']
        if not 0 <= age <= self.cut['perception']['observation_max_age_sec']:
            return None
        if self.identity is not None and (self.scene['epoch'], self.scene['target_id']) != self.identity:
            return None
        return self.scene

    def _start(self, request, response):
        response.success, response.message = self._handover()
        return response

    def _stop_service(self, request, response):
        self.stop_requested = True
        response.success, response.message = True, 'stop queued for I/O timer'
        return response

    def _handover(self):
        arm, scene = self._fresh_arm_state(), self._fresh_scene()
        if self.phase != 'APPROACH' or arm is None or scene is None:
            return False, 'fresh approach, arm and image required'
        if not scene.get('target_visible'):
            return False, 'locked fruit is not currently visible'
        key = (self.session, arm['sequence'])
        target = arm.get('arrival_target') or {}
        if (arm['state'] != 'HARVEST_HOLD' or arm['reason'] != 'approach_complete' or not arm['hold_ready']
                or self.eligible_sequence is None or arm['sequence'] <= self.eligible_sequence or key in self.consumed):
            return False, 'new approach_complete and measured hold required'
        if (target.get('vision_epoch'), target.get('track_id')) != (scene['epoch'], scene['target_id']):
            return False, 'approach target does not match current locked fruit'
        self.consumed.add(key)
        self.identity = (scene['epoch'], scene['target_id'])
        self.cycle_sequence = arm['sequence']
        self.cycle_start = time.monotonic()
        self.blade_closed, self.pedicel_severed, self.fruit_fallen = False, None, None
        self.alignment_steps, self.alignment_travel, self.reobservations = 0, 0., 0
        self.path = []
        self.entry_started = False
        self._phase('OBSERVE', 'approach handover accepted')
        return True, 'accepted; result is published separately on /harvest_cut/result'

    def _phase(self, phase, reason):
        self.phase, self.reason, self.phase_start = phase, reason, time.monotonic()
        self.get_logger().info(f'Cut phase={phase}: {reason}')

    def _motion_complete(self):
        self.targets = None
        self.motion_done = True
        if self.state == self.INITIALIZING:
            self.ready_pub.publish(Bool(data=True))
            self.state = self.WAIT_ARM
            self._phase('WAIT_ARM', 'EE homed, roll at reference and blade open')
        else:
            self.state = 'CUT_IDLE'

    def _ee_move(self, axis, value, phase):
        self.motion_done = False
        # Reuse a strict one-axis state so unrelated out-of-range sensors STOP,
        # rather than being automatically moved into range near a fruit.
        state = self.HARVEST_EXTEND if axis == 'enc4' else self.HARVEST_CLOSE
        self._begin_motion(state, {axis: value})
        self._phase(phase, f'{axis} -> {value}')

    def _arm_move(self, action, phase, after='ALIGN'):
        self.command_id += 1
        self.arm_result = None
        self.arm_command = dict(session=self.session, id=self.command_id, sequence=self.cycle_sequence,
                                kind=action['kind'], pose=action['pose'])
        self.current_action = action
        self.arm_after = after
        self._phase(phase, 'bounded '+action['kind']+' correction')

    def _send_arm(self):
        if self.arm_command is not None:
            self.arm_cmd_pub.publish(String(data=json.dumps(dict(self.arm_command,
                stamp=self.get_clock().now().nanoseconds/1e9))))

    def _stop_all(self, reason):
        self._safe_stop(reason)
        self.targets = None
        self.arm_command = None
        self.arm_cmd_pub.publish(String(data=json.dumps(dict(kind='stop', stamp=self.get_clock().now().nanoseconds/1e9))))
        client = self.arm_clients['hold']
        if client.service_is_ready():
            client.call_async(Trigger.Request())

    def _finish(self, code, reason, retreated=False):
        self._stop_all(reason)
        self._phase('DONE', reason)
        self.cut_result = dict(session=self.session, target=self.identity,
            approach_sequence=self.cycle_sequence, result=code, reason=reason,
            blade_closed=self.blade_closed, pedicel_severed=self.pedicel_severed,
            fruit_fallen=self.fruit_fallen, retreated=retreated,
            stamp=self.get_clock().now().nanoseconds/1e9)
        self.result_pub.publish(String(data=json.dumps(self.cut_result)))

    def _fault(self, reason):
        # Parent initialization can fail before cut-specific publishers exist.
        if not hasattr(self, 'result_pub'):
            return super()._fault(reason)
        if self.state == self.FAULT:
            return
        self._finish('ABORTED', reason)
        self.state = self.FAULT
        self.ready_pub.publish(Bool(data=False))

    def _handle_key(self, key):
        if key == ' ':
            self.stop_requested = True
        elif key.lower() == 'c' and hasattr(self, 'phase') and self.phase == 'DONE':
            values = self.telemetry
            initial = self.settings['initial_pose']
            restored = (values is not None and self.sample_time is not None
                and time.monotonic()-self.sample_time <= self.settings['sensor_timeout_sec']
                and not any(values['pwm']) and all(abs(values[name]-target) <=
                    self.settings['target_tolerance'][name] for name, target in initial.items()))
            if self.entry_started or self.state in (self.FAULT, self.ABORTED) or not restored:
                self.get_logger().warning('reset requires confirmed rail retraction and resolved fault; restart after recovery')
                return
            self.select_pub.publish(String(data=json.dumps('reset')))
            self.identity = None
            self.eligible_sequence = None
            self._request_arm('resume')
            self._phase('WAIT_ARM', 'select a NEW fruit for the next approach')

    def _operate(self, now, values, new_sample):
        scene = self._fresh_scene()
        arm = self._fresh_arm_state()
        if arm is None:
            if self.phase not in ('WAIT_ARM', 'INITIALIZING') or now-self.stage_started > self.settings['arm_startup_timeout_sec']:
                self._fault('arm state timeout')
            return
        if arm['state'] == 'FAULT':
            self._fault('arm fault: '+arm['reason'])
            return
        if self.phase == 'WAIT_ARM':
            if arm['state'] == 'APPROACH':
                self.eligible_sequence = arm['sequence']
                self._phase('APPROACH', 'select/click one fruit; waiting for approach completion')
            return
        if self.phase == 'APPROACH':
            if arm['state'] == 'HARVEST_HOLD':
                if arm['reason'] != 'approach_complete':
                    self._finish('ABORTED', 'manual hold is not approach completion')
                else:
                    self._handover()
            return
        if self.phase == 'DONE':
            return
        if arm['state'] != 'HARVEST_HOLD' or arm['reason'] != 'approach_complete':
            self._finish('ABORTED', 'arm ownership interrupted')
            return
        if now-self.cycle_start > self.motion['max_cycle_sec']:
            self._finish('ABORTED', 'cycle time budget exhausted')
            return
        if scene is None:
            self._finish('ABORTED', 'image/target identity stale; retreat not proven clear')
            return
        if abs(values['pot1']-self.cut['calibration']['roll_reference_count']) > self.motion['roll_tolerance_counts']:
            self._finish('ABORTED', 'roll moved away from calibrated reference')
            return
        if self.phase not in ('ARM_MOVING',) and not arm['hold_ready']:
            self._set_drive([0, 0, 0, 0])
            if now-self.phase_start > self.motion['command_timeout_sec']:
                self._finish('ABORTED', 'measured arm stop not confirmed')
            return
        if self.phase in ('OBSERVE', 'ALIGN', 'REOBSERVE'):
            action = scene.get('action')
            if scene.get('calibration_missing'):
                self._finish('ENTRY_UNREACHABLE', 'missing calibration: '+', '.join(scene['calibration_missing']))
                return
            if action is None:
                if now-self.phase_start > self.motion['max_observe_sec']:
                    view = scene.get('reobserve')
                    if view and self.reobservations < self.motion['max_reobservations']:
                        self.reobservations += 1
                        self.path.append(list(scene['pose']))
                        self._arm_move(view, 'ARM_MOVING')
                    else:
                        self._finish('TARGET_UNIDENTIFIABLE', scene['reason'])
                return
            if scene['stamp'] <= self.last_observation_stamp:
                return
            self.last_observation_stamp = scene['stamp']
            if action['kind'] in ('xy', 'z'):
                if self.alignment_steps >= self.motion['max_alignment_steps']:
                    self._finish('ENTRY_UNREACHABLE', 'alignment step budget exhausted')
                    return
                travel = math.dist(scene['pose'][:3], action['pose'][:3])
                self.alignment_travel += travel
                if self.alignment_travel > self.motion['max_alignment_travel_m']:
                    self._finish('ENTRY_UNREACHABLE', 'alignment travel budget exhausted')
                    return
                self.path.append(list(scene['pose']))
                self.alignment_steps += 1
                self._arm_move(action, 'ARM_MOVING')
            elif action['kind'] == 'rail':
                counts_per_m = self.cut['calibration']['rail_counts_per_m']
                advance = (float(action['target'])-values['enc4'])/counts_per_m
                # The image and EE feedback arrive on different callbacks.
                # Discard a stale proposal instead of skipping encoder steps
                # or reversing an insertion after the measured rail has moved.
                if not 0 < advance <= self.motion['insertion_step_m']+1e-9:
                    return
                self.entry_started = True
                self._ee_move('enc4', action['target'], 'INSERTING')
            elif action['kind'] == 'close':
                if not arm['hold_ready'] or any(values['pwm']):
                    return
                self._ee_move(self.settings['hook_feedback_axis'],
                              self.settings['harvest_pose'][self.settings['hook_feedback_axis']], 'CLOSING')
            return
        if self.phase == 'ARM_MOVING':
            if not scene.get('target_visible'):
                self._finish('ABORTED', 'target obscured during alignment; stopped')
                return
            if scene.get('active_command_id') != self.command_id:
                if now-self.phase_start > .7:
                    self._finish('ABORTED', 'fresh motion sweep proof missing')
                return
            if not scene.get('active_motion_clear'):
                self._finish('ABORTED', 'obstacle/unknown depth in active motion sweep')
                return
            self._send_arm()
            result = self.arm_result
            if result and result['id'] == self.command_id:
                if result['state'] == 'DONE':
                    self.arm_command = None
                    self._phase(self.arm_after, 'motion completed; wait for new observed geometry')
                    self.last_observation_stamp = scene['stamp']
                elif result['state'] in ('REJECTED', 'ABORTED'):
                    self._finish('ENTRY_UNREACHABLE', result['reason'])
            if now-self.phase_start > self.motion['command_timeout_sec']:
                self._finish('ABORTED', 'arm command/completion timeout')
            return
        if self.phase in ('INSERTING', 'CLOSING'):
            # Stop rather than completing the last blind command if the branch
            # is occluded, moves, or is no longer demonstrably safe to close.
            if not scene.get('target_visible') or not scene.get('stable') or scene.get('action') is None:
                self._finish('ABORTED', 'visibility/geometry lost during entry or closure: '+scene['reason'])
                return
            if self.phase == 'CLOSING' and scene['action']['kind'] != 'close':
                self._finish('ABORTED', 'cut permission revoked')
                return
            self._drive_targets(now, values, new_sample)
            if self.motion_done:
                if self.phase == 'CLOSING':
                    self.blade_closed = True
                    self._phase('VERIFY', 'blade closed; severance and fall are not yet established')
                else:
                    self._phase('ALIGN', 'rail stopped; require new image before further entry')
                self.last_observation_stamp = scene['stamp']
            return
        if self.phase == 'VERIFY':
            # The current model has no trained severance/fall event detector.
            # Preserve UNKNOWN rather than interpreting disappeared masks as success.
            if scene.get('pedicel_severed') is True:
                self.pedicel_severed = True
            if now-self.phase_start >= self.motion['verification_timeout_sec']:
                self._phase('RETREAT', 'verification complete; retract only through observed clear corridor')
            return
        if self.phase == 'RETREAT':
            retreat = scene.get('retreat')
            if retreat is None:
                self._finish('CUT_RESULT_UNKNOWN', 'retreat not observable/clear: '+scene.get('sweep_rejection', scene['reason']))
            else:
                self._ee_move('enc4', retreat['target'], 'RETRACTING')
            return
        if self.phase == 'RETRACTING':
            if scene.get('retreat') is None and values['enc4'] != self.settings['initial_pose']['enc4']:
                self._finish('CUT_RESULT_UNKNOWN', 'retreat corridor lost; outputs stopped')
                return
            self._drive_targets(now, values, new_sample)
            if self.motion_done:
                self.entry_started = False
                self._ee_move(self.settings['hook_feedback_axis'],
                              self.settings['initial_pose'][self.settings['hook_feedback_axis']], 'OPENING')
            return
        if self.phase == 'OPENING':
            if scene.get('retreat') is None:
                self._finish('CUT_RESULT_UNKNOWN', 'opening tool volume no longer observable/clear')
                return
            self._drive_targets(now, values, new_sample)
            if self.motion_done:
                self._phase('RETREAT_ARM', 'rail retracted; recheck and reverse alignment path')
        if self.phase == 'RETREAT_ARM':
            if self.path:
                current = scene['pose']
                target = self.path[-1]
                delta = [target[i]-current[i] for i in range(3)]
                if math.dist(current[:3], target[:3]) <= self.motion['align_tolerance_m']:
                    self.path.pop()
                    return
                goal = list(current)
                if abs(delta[2]) > self.motion['z_tolerance_m']:
                    goal[2] += max(-self.motion['align_step_m'], min(self.motion['align_step_m'], delta[2]))
                    kind = 'z'
                else:
                    length = math.hypot(delta[0], delta[1])
                    scale = min(1., self.motion['align_step_m']/max(length, 1e-9))
                    goal[0] += delta[0]*scale
                    goal[1] += delta[1]*scale
                    kind = 'xy'
                # Use the yaw captured before alignment, independent of current feedback.
                goal[3] = self.path[0][3]
                self._arm_move(dict(kind=kind, pose=goal), 'ARM_MOVING', after='RETREAT_ARM')
                return
            self._phase('RESULT_OBSERVE', 'alignment path retreated; inspect visible stem separation')
        if self.phase == 'RESULT_OBSERVE':
            if scene.get('pedicel_severed') is True:
                self.pedicel_severed = True
                self._finish('CUT_CONFIRMED_VISUAL', 'visible separation confirmed; fruit fall unconfirmed', True)
            elif now-self.phase_start >= self.motion['verification_timeout_sec']:
                self._finish('CUT_RESULT_UNKNOWN', 'blade cycle and rail retreat complete; severance/fall unconfirmed', True)

    def _tick(self):
        now = time.monotonic()
        period = None if not hasattr(self, 'previous_cut_tick') else now-self.previous_cut_tick
        self.previous_cut_tick = now
        try:
            self._keyboard()
            values, seq, sampled = self.io.poll(now)
            self.telemetry, self.sample_seq, self.sample_time = values, seq, sampled
            new_sample = seq != self.last_sample_seq
            self.last_sample_seq = seq
            if values is not None:
                self._validate_values(values)
            if self.stop_requested:
                self.stop_requested = False
                self._finish('ABORTED', 'operator stop; no automatic retreat during manual stop')
                self.state = self.ABORTED
            elif self.state in (self.FAULT, self.ABORTED):
                pass
            elif values is None or sampled is None or now-sampled > self.settings['sensor_timeout_sec']:
                if self.received_telemetry or now-self.stage_started > self.settings['encoder_homing']['initial_telemetry_timeout_sec']:
                    raise TimeoutError('EE telemetry stale')
            elif self.state == self.WAIT_HOME:
                self._request_homing(values, now)
            elif self.state == self.HOMING:
                self._monitor_homing(values, new_sample, now)
            elif self.state == self.INITIALIZING:
                self._drive_targets(now, values, new_sample)
            elif self.state == self.WAIT_CALIBRATION:
                pass
            else:
                self._operate(now, values, new_sample)
            if values is not None and sampled is not None and now-sampled <= self.settings['sensor_timeout_sec']:
                self.received_telemetry = True
            if self.state not in (self.FAULT, self.ABORTED, self.WAIT_HOME, self.HOMING, self.WAIT_CALIBRATION):
                self.alive_pub.publish(Bool(data=True))
            if now-self.last_hb >= self.settings['heartbeat_period_sec']:
                self.io.heartbeat()
                self.last_hb = now
            if now-self.last_diag >= .1:
                self.state_pub.publish(String(data=json.dumps(dict(state=self.state, phase=self.phase,
                    stamp=self.get_clock().now().nanoseconds/1e9,
                    reason=self.reason, sensor=values, sensor_age_sec=None if sampled is None else now-sampled,
                    targets=self.targets, drive=getattr(self, 'last_drive', [0]*4)), allow_nan=False)))
                self.cut_state_pub.publish(String(data=json.dumps(dict(phase=self.phase, reason=self.reason,
                    target=self.identity, blade_closed=self.blade_closed, pedicel_severed=self.pedicel_severed,
                    fruit_fallen=self.fruit_fallen, alignment_steps=self.alignment_steps,
                    elapsed_sec=0. if self.cycle_start is None else now-self.cycle_start,
                    period_sec=period, processing_sec=time.monotonic()-now,
                    stamp=self.get_clock().now().nanoseconds/1e9), allow_nan=False)))
                self.intent_pub.publish(String(data=json.dumps(dict(phase=self.phase, target=self.identity,
                    view_index=self.reobservations,
                    arm_pose=None if self.arm_command is None else self.arm_command['pose'],
                    arm_id=None if self.arm_command is None else self.arm_command['id']))))
                self.last_diag = now
        except Exception as exc:
            self._fault(str(exc))


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = SingleThreadedExecutor()
    try:
        node = PedicelHarvest()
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
