"""Y translation allocation and parallel pixel Z correction. No ROS nodes.

The arm base translates in world +Y by the pulse-estimated Y stage position.
The arm keeps its configured fore/aft posture; only lateral reach may unfold it.
Serial methods are called exclusively by the owning tracker control timer.
"""
import math
import time
import numpy as np

from .z_tracking import PixelZTrackingCoordinator


class LateralArmPlanner:
    """Exact planar 3R IK, bounded search around the preferred arm Y coordinate."""
    def __init__(self, solver, config, preferred_y):
        self.solver, self.cfg = solver, config
        self.preferred_y = float(preferred_y)
        self.allowance = float(config.get('arm_y_adjustment_m', .06))
        self.resolution = float(config.get('arm_y_search_step_m', .002))
        self.margin = math.radians(float(config.get('joint_reserve_margin_deg', 3.)))
        if (not np.isfinite([self.preferred_y, self.allowance, self.resolution, self.margin]).all()
                or not 0 <= self.allowance <= .15 or not .001 <= self.resolution <= .02
                or not 0 <= self.margin <= math.radians(15)):
            raise ValueError('invalid lateral arm posture search bounds')

    def candidates(self, x, y, yaw, measured):
        # FK first link is R(q1)*[Link1, Link2], not a second moving link.
        l1, offset, l2, tool = self.solver.lengths
        base = math.hypot(l1, offset)
        beta = math.atan2(offset, l1)
        wx, wy = x-tool*math.cos(yaw), y-tool*math.sin(yaw)
        c = (wx*wx+wy*wy-base*base-l2*l2)/(2*base*l2)
        if abs(c) > 1+1e-10:
            return []
        result = []
        for sign in (-1, 1):
            elbow = sign*math.acos(max(-1., min(1., c)))
            shoulder = math.atan2(wy, wx)-math.atan2(l2*math.sin(elbow), base+l2*math.cos(elbow))-beta
            for winding in (-1, 0, 1):
                q1, q2 = shoulder+2*math.pi*winding, elbow+beta
                for turn in (-1, 0, 1):
                    joints = np.array([q1, q2, yaw+turn*2*math.pi-q1-q2])
                    if (np.all(joints >= self.solver.limits[:, 0]+self.margin) and
                            np.all(joints <= self.solver.limits[:, 1]-self.margin)):
                        fk = self.solver.forward_kinematics(joints)
                        if np.linalg.norm(fk[:2]-[x,y]) < 1e-8 and abs(self.solver.wrap(fk[2]-yaw)) < 1e-8:
                            result.append(joints)
        return sorted(result, key=lambda q: np.linalg.norm(q-measured))

    def solve(self, x, yaw, measured, stage_position=None, world_y=None, stage_bounds=None):
        if not np.isfinite([x, yaw, *measured]).all():
            return None
        measured = np.asarray(measured, dtype=float)
        # Switching elbow branches requires a planned move through a straight
        # arm. Following the opposite joint target directly can move X away
        # from a nearby Cartesian goal while the arm unfolds.
        elbow_zero = math.atan2(self.solver.lengths[1], self.solver.lengths[0])
        elbow = measured[1] - elbow_zero
        branch = 1.0 if elbow >= 0.0 else -1.0
        # Minimum Y departure first. Depth errors never request arm Y motion.
        # A stage stroke limit is NOT a reason to extend the arm forward.
        offsets = [0.]
        for delta in np.arange(self.resolution, self.allowance+1e-9, self.resolution):
            offsets.extend([-float(delta), float(delta)])
        for offset in offsets:
            y = self.preferred_y+offset
            joints = [q for q in self.candidates(x, y, yaw, measured)
                      if branch * (q[1] - elbow_zero) >= -1e-9]
            if not joints:
                continue
            stage_goal = None if world_y is None else world_y-y
            if stage_bounds is not None and not stage_bounds[0] <= stage_goal <= stage_bounds[1]:
                return None
            return dict(joints=joints[0], arm_y=y, arm_y_adjustment_m=offset, stage_goal_m=stage_goal)
        return None


class YStopFence:
    """Wait for telemetry produced after a stop, including firmware settling.

    A serial write is not a stop acknowledgement. In particular, YSTOP puts
    even an idle Pico into STOPPING. Do not reuse its pre-write IDLE snapshot
    to start YHOME. The device timestamp also rejects buffered old reports.
    """
    def __init__(self, state, requested_at, settle_sec):
        self.requested_at = requested_at
        self.minimum_wait = settle_sec + .1
        self.previous_device_stamp = (state or {}).get('device_stamp_ms')

    def ready(self, state, now):
        if (state is None or now-self.requested_at < self.minimum_wait or
                state['received'] <= self.requested_at or
                state['phase'] != 0 or state['direction'] != 0 or
                state['reason'] != 'STOP_REQUESTED'):
            return False
        if self.previous_device_stamp is not None:
            stamp = state.get('device_stamp_ms')
            if stamp is None:
                return False
            delta = (stamp-self.previous_device_stamp) % (2**32)
            if not 0 < delta < 2**31:
                return False
        return True


class YStageCoordinator:
    """Latest goals, explicit origin, measured completion, no background I/O."""
    def __init__(self, backend, config, automatic_home):
        self.backend, self.cfg = backend, config
        for key, default, lower, upper in [('home_timeout_sec',0.,0.,300.),
                ('continuous_run_sec',7.,.5,8.)]:
            value = float(config.get(key,default))
            if not math.isfinite(value) or not lower <= value <= upper:
                raise ValueError(f'y_stage_tracking.{key} outside supported timing bounds')
        self.automatic_home = automatic_home
        self.state = None
        self.phase, self.reason = 'STARTUP', 'waiting_for_firmware'
        self.started = None
        self.command_id = int(time.time()*1000) % 1000000000
        self.pending_id = None
        self.home_attempted = False
        self.release_attempted = False
        self.goal_active = False
        self.goal_m = None
        self.run_started = None
        self.rest_until = 0.
        self.last_action = -math.inf

    @property
    def ready(self):
        return (self.phase == 'READY' and self.state is not None and self.backend.configured
                and self.state['enabled'] and self.state['homed'] and self.state['fault'] == 'NONE')

    def sequence(self):
        self.command_id = self.command_id % 2147483646+1
        return self.command_id

    def poll(self, now):
        self.state = self.backend.tick(now)
        if self.state is not None and self.state['fault'] != 'NONE':
            raise RuntimeError('Y stage firmware fault: '+self.state['fault'])
        return self.state

    def startup(self, now):
        if self.started is None:
            self.started = now
        s = self.state
        if s is None or not self.backend.configured:
            return False
        timeout = float(self.cfg.get('home_timeout_sec', 0.))
        if timeout and now-self.started > timeout:
            raise RuntimeError('Y stage initialization timeout')
        if not self.automatic_home and not s['homed']:
            self.phase, self.reason = 'NEEDS_HOME', 'explicit_home_required'
            return False
        if not s['enabled']:
            if s['phase'] == 0 and now-self.last_action > .3:
                self.backend.send('YARM')
                self.last_action = now
            return False
        if self.phase == 'RELEASING_LIMIT':
            if s['command_id'] != self.pending_id or s['phase'] != 0:
                return False
            if s['limit_active']:
                raise RuntimeError('Y lower switch did not release after bounded positive jog')
            self.phase = 'STARTUP'
        if self.phase == 'HOMING':
            if s['command_id'] != self.pending_id or s['phase'] != 0:
                return False
            if not s['homed'] or s['reason'] != 'HOME_COMPLETE' or not s['limit_active']:
                raise RuntimeError('Y homing completion mismatch')
            self.phase, self.reason = 'READY', 'home_complete'
            return True
        if self.automatic_home and not self.home_attempted:
            if s['phase'] != 0:
                return False
            if s['limit_active']:
                if self.release_attempted:
                    raise RuntimeError('Y switch remains active; inspect NC circuit')
                if s['last_direction'] < 0 and s['reversal_remaining_sec'] > 0:
                    return False
                self.pending_id = self.sequence()
                self.backend.send(f'YJOG,{self.pending_id},1,{round(self.cfg["jog_duration_sec"]*1000)}')
                self.release_attempted = True
                self.phase, self.reason = 'RELEASING_LIMIT', 'bounded_release_before_homing'
                return False
            if s['last_direction'] > 0 and s['reversal_remaining_sec'] > 0:
                self.reason = 'waiting_for_home_reversal_rest'
                return False
            self.pending_id = self.sequence()
            self.backend.send(f'YHOME,{self.pending_id}')
            self.home_attempted = True
            self.phase, self.reason = 'HOMING', 'homing_to_lower_limit'
            return False
        self.phase, self.reason = 'READY', 'referenced_and_enabled'
        return True

    def hold(self, reason):
        if self.goal_active:
            self.backend.send('YSTOP')
        self.goal_active = False
        self.goal_m = None
        self.run_started = None
        self.reason = reason

    def command(self, target, now):
        if not self.ready:
            raise RuntimeError('Y tracking requires enabled referenced stage')
        if not math.isfinite(target) or not 0 <= target <= self.cfg['goal_max_m']:
            raise RuntimeError('Y target outside operating range; arm must not take over depth motion')
        # Preserve the firmware's 10s run bound. Make a measured stop first.
        if self.state['direction']:
            if self.run_started is None:
                self.run_started = now
            if now-self.run_started >= float(self.cfg.get('continuous_run_sec', 7.)):
                self.hold('bounded_continuous_run_settling')
                self.rest_until = now+float(self.cfg['settle_sec'])+.2
                return
        else:
            self.run_started = None
        if now < self.rest_until or self.state['phase'] in (2,3):
            return
        self.goal_m = target
        self.backend.send(f'YGOAL,{self.sequence()},{round(target/self.cfg["m_per_pulse"])}')
        self.goal_active = True
        self.reason = 'position_tracking'

    def diagnostics(self, stamp):
        s = self.state
        return dict(stamp=stamp, phase=self.phase, reason=self.reason, ready=self.ready,
            position_m=None if s is None or not s['homed'] else s['position_pulses']*self.cfg['m_per_pulse'],
            goal_m=self.goal_m, firmware=s, position_source='single_channel_speed_pulse_estimate')


class ConcurrentPixelZ(PixelZTrackingCoordinator):
    """Legacy verified homing; pixel feedback may run alongside XY and Y stage."""
    def __init__(self, cfg, backend):
        super().__init__(cfg, backend)
        self.parallel_active = False

    @property
    def owns_xy(self):
        if not self.parallel_active:
            return super().owns_xy
        return self.phase in ('FAULT','NEEDS_HOME','WAITING_STATUS') or self.homing or self.home_pending

    def _begin_segment(self, now):
        super()._begin_segment(now)
        if self.phase != 'FAULT':
            self.reason = 'pixel_z_segment_parallel_xyz'

    def step_parallel(self, now, ros_now, joints):
        self.parallel_active = True
        self.state = self.backend.tick(now)
        if self.state is None or not self.state['homed']:
            raise RuntimeError('Parallel Z requires a referenced axis')
        if self.stop_pending or self.phase == 'FAULT' or self.state.get('fault','NONE') != 'NONE':
            raise RuntimeError('Z fault: '+str(self.stop_reason or self.reason or self.state['fault']))
        if self.home_pending:
            raise RuntimeError('Stop parallel tracking before requesting Z homing')
        if self.observation_hold_pending is not None:
            self._hold_for_observation(now, ros_now, self.observation_hold_pending)
            self.observation_hold_pending = None
        fresh = self._fresh(now, ros_now)
        if self.cycle_started is not None and self.pixel_meta and self.pixel_meta['track_id'] != self.active_track_id:
            raise RuntimeError('Z target identity changed')
        if not fresh:
            if self.phase not in ('IDLE','OBSERVATION_HOLD'):
                self._hold_for_observation(now, ros_now, 'fresh_image_required')
            return
        if self.phase == 'OBSERVATION_HOLD':
            if self.state['busy'] or self.state.get('received_monotonic',now) <= self.phase_started:
                if now-self.phase_started > self.cfg['move_timeout_sec']:
                    raise RuntimeError('Z failed to stop for observation hold')
                return
            if self.observation[1] != self.recovery_stamp:
                self.recovery_stamp = self.observation[1]
                self.recovery_samples += 1
            if self.recovery_samples < self.cfg['observation_recovery_samples']:
                return
            if self.cycle_started is not None:
                # A short occlusion must not replenish the travel allowance.
                # Only the time spent safely held is excluded from motion time.
                self.cycle_started += now-self.observation_hold_started
                self.phase = 'WAITING_IMAGE'
            else:
                self.phase = 'IDLE'
        error = self.observation[0]
        if self.phase == 'IDLE':
            if abs(error) < self.cfg['trigger_ratio']:
                self.reason = 'inside_outer_pixel_band'
                return
            self.cycle_started = now
            self.cycle_travel = 0.
            self.active_track_id = self.pixel_meta['track_id']
            self._begin_segment(now)
        if self.cycle_started is not None and now-self.cycle_started > self.cfg['move_timeout_sec']:
            raise RuntimeError('Z pixel cycle timeout')
        if self.phase == 'MOVING_Z':
            direction = (1 if error > 0 else -1)*self.pixel_meta['direction_per_error']
            if abs(error) <= self.cfg['stop_ratio'] or direction != self.move_direction:
                self.backend.stop()
                self.phase, self.phase_started = 'STOPPING_Z', now
            elif self.state['command_id'] == self.active_id and not self.state['busy']:
                if abs(self.state['position_m']-self.target) > .0011:
                    raise RuntimeError('Z completion mismatch')
                self._wait_new_image(now, ros_now)
            return
        if self.phase == 'STOPPING_Z':
            if self.state['command_id'] == self.active_id and not self.state['busy']:
                self._wait_new_image(now, ros_now)
            return
        if self.phase == 'WAITING_IMAGE':
            if abs(error) <= self.cfg['stop_ratio']:
                self.phase, self.phase_started = 'SETTLING', now
            else:
                self._begin_segment(now)
        elif self.phase == 'SETTLING':
            if abs(error) > self.cfg['stop_ratio']:
                self._begin_segment(now)
            elif now-self.phase_started >= self.cfg['settle_sec']:
                self.phase, self.reason = 'IDLE', 'inside_inner_pixel_band'
                self.cycle_started = None

    def diagnostics(self, stamp):
        result = super().diagnostics(stamp)
        result['simultaneous_xyz'] = self.parallel_active
        return result
