"""Single-owner nonblocking transport and a simulated Y stage. No ROS nodes."""
import math
import time

import yaml


def load_config(path):
    with open(path, encoding='utf-8') as stream:
        cfg = yaml.safe_load(stream)
    return validate_config(cfg)


def validate_config(cfg):
    """Also accept the Y block of the unified tracking configuration."""
    if not isinstance(cfg, dict):
        raise ValueError('Y config must be a mapping')
    cfg = dict(cfg)
    positive = ('control_rate_hz', 'goal_timeout_sec', 'goal_future_tolerance_sec',
        'communication_timeout_sec', 'startup_timeout_sec', 'max_position_m', 'upper_margin_m',
        'gear_module_mm', 'pinion_teeth', 'gear_ratio', 'motor_pulses_per_revolution',
        'position_tolerance_m', 'stop_advance_m', 'stall_timeout_sec', 'settle_sec',
        'jog_duration_sec', 'jog_max_pulses', 'home_max_travel_m', 'sim_speed_m_s', 'reversal_rest_sec')
    for key in positive:
        value = float(cfg[key])
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f'{key} must be finite and positive')
    if (not 10 <= cfg['control_rate_hz'] <= 50 or cfg['goal_timeout_sec'] > .5 or
            cfg['max_position_m'] > .450 or cfg['upper_margin_m'] >= cfg['max_position_m'] or
            not .020 <= cfg['jog_duration_sec'] <= .500 or
            not 1 <= cfg['jog_max_pulses'] <= 100 or int(cfg['jog_max_pulses']) != cfg['jog_max_pulses'] or
            not .250 <= cfg['stall_timeout_sec'] <= 5. or not .100 <= cfg['settle_sec'] <= 3. or
            cfg['home_max_travel_m'] > .450 or not .1 <= cfg['reversal_rest_sec'] <= 10. or
            not str(cfg.get('serial_number', '')).strip() or
            not str(cfg.get('frame_id', '')).strip() or not str(cfg.get('joint_name', '')).strip()):
        raise ValueError('invalid Y timing, mechanical range, jog bound, or identity')
    cfg['m_per_pulse'] = math.pi*cfg['gear_module_mm']*cfg['pinion_teeth']/(
        cfg['gear_ratio']*cfg['motor_pulses_per_revolution'])*.001
    cfg['max_pulses'] = math.floor(cfg['max_position_m']/cfg['m_per_pulse'])
    cfg['margin_pulses'] = math.ceil(cfg['upper_margin_m']/cfg['m_per_pulse'])
    cfg['tolerance_pulses'] = math.ceil(cfg['position_tolerance_m']/cfg['m_per_pulse'])
    cfg['brake_pulses'] = math.ceil(cfg['stop_advance_m']/cfg['m_per_pulse'])
    cfg['goal_max_m'] = (cfg['max_pulses']-cfg['margin_pulses'])*cfg['m_per_pulse']
    if (not 1 <= cfg['max_pulses'] <= 2864 or
            min(cfg['margin_pulses'], cfg['tolerance_pulses'], cfg['brake_pulses']) < 1 or
            max(cfg['margin_pulses'], cfg['tolerance_pulses'], cfg['brake_pulses']) >= cfg['max_pulses']):
        raise ValueError('pulse conversion disagrees with the compiled 450mm firmware bounds')
    return cfg


def configuration_command(cfg):
    values = [cfg['max_pulses'], cfg['margin_pulses'], cfg['tolerance_pulses'],
        cfg['brake_pulses'], round(cfg['stall_timeout_sec']*1000), round(cfg['settle_sec']*1000),
        math.floor(cfg['home_max_travel_m']/cfg['m_per_pulse']), int(cfg['jog_max_pulses']),
        round(cfg['reversal_rest_sec']*1000), 1]
    return 'YCFG,'+','.join(map(str, values))


class SerialBackend:
    def __init__(self, cfg):
        import serial
        from serial.tools import list_ports
        matches = [p for p in list_ports.comports() if p.serial_number == str(cfg['serial_number'])]
        if len(matches) != 1:
            raise RuntimeError(f"Expected one Y Pico serial={cfg['serial_number']}, found {len(matches)}")
        if matches[0].product != 'Y_STAGE_V1':
            raise RuntimeError('Target is not Y_STAGE_V1 firmware; no port opened or motion sent')
        # USB CDC can briefly stall while the Pico is servicing a long
        # homing/telemetry cycle. 20ms was shorter than that observed jitter
        # and caused a healthy Y link to latch the whole arm tracker.
        self.port = serial.Serial(matches[0].device, cfg['baudrate'], timeout=0,
                                  write_timeout=.10, exclusive=True)
        self.cfg, self.buffer = cfg, bytearray()
        self.verified = self.configured = self.config_sent = False
        self.state = None
        self.started = self.received = time.monotonic()
        self.last_query = -math.inf
        self.startup_disarmed_at = None
        self.startup_disarmed_device_stamp = None

    def send(self, command):
        if command != 'YINFO' and not self.verified:
            raise RuntimeError('Y firmware handshake not complete')
        try:
            self.port.write((command+'\n').encode('ascii'))
        except Exception as exc:
            raise RuntimeError(f'Y serial write failed for {command}: {exc}') from exc

    def tick(self, now):
        if now-self.last_query >= .09:
            self.send('YINFO')  # Read/heartbeat only; never enables motion.
            self.last_query = now
        self.buffer.extend(self.port.read(min(4096, self.port.in_waiting)))
        if len(self.buffer) > 8192:
            raise RuntimeError('Y serial receive overflow')
        while b'\n' in self.buffer:
            raw, _, self.buffer = self.buffer.partition(b'\n')
            line = raw.decode('ascii', errors='strict').strip()
            if line == 'YHELLO,1':
                self.verified = True
            elif line == 'YCONFIG,OK':
                self.configured = True
            elif line.startswith('YERR,'):
                raise RuntimeError('Y Pico rejected command: '+line)
            elif line.startswith('YSTATE,'):
                p = line.split(',')
                if len(p) != 15:
                    raise RuntimeError('Malformed Y state')
                stamp, position, pulses, direction, limit, homed, armed, phase, goal, seq = map(int, p[1:11])
                previous_direction, reverse_ms = map(int, p[13:15])
                if (direction not in (-1, 0, 1) or any(v not in (0, 1) for v in (limit, homed, armed)) or
                        phase not in range(5) or pulses < 0 or stamp < 0 or seq < 0 or
                        previous_direction not in (-1, 0, 1) or not 0 <= reverse_ms <= 10000):
                    raise RuntimeError('Invalid Y state values')
                self.state = dict(position_pulses=position, pulses=pulses, direction=direction,
                    limit_active=bool(limit), homed=bool(homed), enabled=bool(armed), phase=phase,
                    target_pulses=None if goal == -2147483648 else goal, command_id=seq,
                    fault=p[11], reason=p[12], received=now, device_stamp_ms=stamp,
                    last_direction=previous_direction, reversal_remaining_sec=reverse_ms/1000)
                self.received = now
        if self.verified and self.startup_disarmed_at is None:
            self.send('YDISARM')
            self.startup_disarmed_at = now
            self.startup_disarmed_device_stamp = None if self.state is None else self.state['device_stamp_ms']
        elif (self.verified and not self.config_sent and self.state is not None and
                now-self.startup_disarmed_at >= self.cfg['settle_sec']+.1 and
                self.state['received'] > self.startup_disarmed_at and self.state['phase'] == 0 and
                self.state['reason'] == 'DISABLED' and not self.state['enabled'] and
                (self.startup_disarmed_device_stamp is None or
                 0 < (self.state['device_stamp_ms']-self.startup_disarmed_device_stamp) % (2**32) < 2**31)):
            self.send(configuration_command(self.cfg))
            self.config_sent = True
        timeout = self.cfg['communication_timeout_sec'] if self.configured else self.cfg['startup_timeout_sec']
        if now-(self.received if self.configured else self.started) > timeout:
            raise TimeoutError('Y telemetry/firmware configuration timeout; no automatic reconnect')
        return self.state

    def close(self):
        try:
            if self.verified and self.port.is_open:
                self.send('YDISARM')
        finally:
            self.port.close()


class SimulatedBackend:
    """Simulates the protocol and single-channel estimate, not driver mechanics."""
    def __init__(self, cfg):
        self.cfg, self.configured = cfg, True
        self.position = .100/cfg['m_per_pulse']
        self.pulses = 0.
        self.enabled = self.homed = False
        self.phase, self.direction, self.seq = 0, 0, 0
        self.target = None
        self.reason, self.fault = 'BOOT_DISABLED', 'NONE'
        self.last = None
        self.started = self.stopped = 0.
        self.end = 0.
        self.home_contact = False
        self.completed = None
        self.last_direction = 0

    def _stop(self, reason):
        self.direction = 0
        self.phase = 4
        self.stopped = time.monotonic()
        self.reason = reason

    def send(self, command):
        p = command.split(',')
        now = time.monotonic()
        if p[0] == 'YDISARM':
            self.enabled = False
            self.target = None
            self._stop('DISABLED')
        elif p[0] == 'YSTOP':
            self.target = None
            self.completed = None
            self._stop('STOP_REQUESTED')
        elif p[0] == 'YCLEAR':
            self.fault = 'NONE'
            self.enabled = False
            self.target = None
            self.reason = 'FAULT_CLEARED_DISABLED'
        elif p[0] == 'YARM':
            self.enabled = True
            self.completed = None
        elif p[0] == 'YGOAL':
            seq, target = map(int, p[1:])
            if self.target is None or abs(target-self.target) > self.cfg['tolerance_pulses']:
                self.completed = None
                if self.phase == 1 and (target-self.position)*self.direction < 0:
                    self._stop('RETARGET_WAIT_FOR_STOP')
            self.seq, self.target = seq, target
        elif p[0] == 'YHOME':
            if self.phase != 0 or self.position <= 0 or int(p[1]) < 1:
                raise RuntimeError('Y Pico rejected command: YERR,HOME_REQUIRES_IDLE_AND_RELEASED_SWITCH')
            if self.last_direction > 0 and now-self.stopped < self.cfg['reversal_rest_sec']:
                raise RuntimeError('Y Pico rejected command: YERR,WAIT_REVERSAL_REST')
            self.seq = int(p[1])
            self.target, self.homed = None, False
            self.phase, self.direction, self.started = 3, -1, now
            self.last_direction = -1
            self.start_pulses = self.pulses
            self.completed = None
            self.reason = 'HOMING_TO_LOWER_LIMIT'
        elif p[0] == 'YJOG':
            self.seq, self.direction, duration = map(int, p[1:])
            self.phase, self.started = 2, now
            self.last_direction = self.direction
            self.end = now+duration/1000
            self.start_pulses = self.pulses
            self.reason = 'BOUNDED_JOG'

    def tick(self, now):
        dt = 0. if self.last is None else min(.2, max(0., now-self.last))
        self.last = now
        if self.enabled and self.phase == 0 and self.homed and self.target is not None:
            error = self.target-self.position
            if ((self.completed is None or abs(self.target-self.completed) > self.cfg['tolerance_pulses']) and
                    abs(error) > max(self.cfg['tolerance_pulses'],self.cfg['brake_pulses'])):
                direction = 1 if error > 0 else -1
                if self.last_direction and direction != self.last_direction and now-self.stopped < self.cfg['reversal_rest_sec']:
                    self.reason = 'WAIT_REVERSAL_REST'
                else:
                    self.direction = self.last_direction = direction
                    self.phase, self.started = 1, now
                    self.reason = 'POSITION_TRACKING'
        if self.direction:
            delta = self.cfg['sim_speed_m_s']/self.cfg['m_per_pulse']*dt
            if self.phase == 1:
                delta = min(delta, abs(self.target-self.position))
            self.position += self.direction*delta
            self.pulses += delta
            if self.position <= 0:
                self.position = 0.
                if self.phase == 3:
                    self.home_contact = True
                    self._stop('HOME_CONTACT_SETTLING')
                else:
                    self.fault, self.homed, self.enabled = 'LOWER_LIMIT', False, False
                    self._stop('LOWER_LIMIT')
            elif self.phase == 1 and (self.target-self.position)*self.direction <= max(self.cfg['tolerance_pulses'],self.cfg['brake_pulses']):
                self.completed = self.target
                self._stop('TARGET_STOP_COMMAND')
            elif self.phase == 2 and (now >= self.end or self.pulses-self.start_pulses >= self.cfg['jog_max_pulses']):
                self._stop('JOG_COMPLETE_SETTLING')
            if self.homed and self.position > self.cfg['max_pulses']:
                self.fault, self.homed, self.enabled = 'POSITION_RANGE', False, False
                self.target = None
                self._stop('POSITION_RANGE')
            elif self.homed and self.direction > 0 and self.position >= self.cfg['max_pulses']-self.cfg['margin_pulses']:
                self.target = None
                self._stop('UPPER_SOFT_LIMIT')
            if self.phase == 3 and self.pulses-self.start_pulses >= math.floor(self.cfg['home_max_travel_m']/self.cfg['m_per_pulse']):
                self.fault, self.homed, self.enabled = 'HOME_TRAVEL_LIMIT', False, False
                self._stop('HOME_TRAVEL_LIMIT')
            if self.direction and self.phase != 3 and now-self.started >= 10.:
                self.fault, self.homed, self.enabled = 'RUN_TIMEOUT', False, False
                self._stop('RUN_TIMEOUT')
        if self.phase == 4 and now-self.stopped >= self.cfg['settle_sec']:
            self.phase = 0
            if self.home_contact:
                self.homed, self.home_contact = True, False
                self.reason = 'HOME_COMPLETE'
        return dict(position_pulses=round(self.position), pulses=round(self.pulses), direction=self.direction,
            limit_active=self.position <= 0, homed=self.homed, enabled=self.enabled, phase=self.phase,
            target_pulses=self.target, command_id=self.seq, fault=self.fault, reason=self.reason, received=now,
            device_stamp_ms=int(now*1000) % (2**32),
            last_direction=self.last_direction,
            reversal_remaining_sec=max(0.,self.cfg['reversal_rest_sec']-(now-self.stopped)) if self.last_direction else 0.)

    def close(self):
        self.send('YDISARM')
