"""Local RPC into the arm process which exclusively owns U2D2.

The server accepts only EE IDs 2..4. ID5 remains controlled by arm IK.
"""

import json
import math
import os
import socket
import socketserver
import struct
import threading
import time

DEFAULT_LIMITS_DEG = {2: (90.0, 270.0), 3: (90.0, 190.0), 4: (170.0, 270.0)}
MAX_ENCODER_ANGLE_DEG = 4095 * 360 / 4096
READ_ATTEMPTS = 3
DYNAMIXEL_CRC_ERROR = 0x03


def validate_angle_range(motor_id, bounds):
    try:
        low, high = map(float, bounds)
    except (TypeError, ValueError, OverflowError):
        raise ValueError(f"EE ID{motor_id:02d} requires two numeric angle limits") from None
    if not 0.0 <= low < high <= MAX_ENCODER_ANGLE_DEG:
        raise ValueError(
            f"EE ID{motor_id:02d} limits must be ordered within "
            f"0..{MAX_ENCODER_ANGLE_DEG:.4f} deg; got [{low:g}, {high:g}]"
        )
    return low, high


class CorruptSyncRead(RuntimeError):
    """A corrupt EE read cannot contribute data to a telemetry sample."""

    def __init__(self, message, *, device_crc=False):
        super().__init__(message)
        self.device_crc = device_crc


def request(path, operation, **fields):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(3.0 if operation == "enable" else 1.0)
        client.connect(path)
        client.sendall((json.dumps(dict(op=operation, **fields)) + "\n").encode())
        data = client.makefile("rb").readline(16384)
    result = json.loads(data)
    if result.get("error_code") == "ee_sync_read_corrupt":
        raise CorruptSyncRead(result["error"])
    if "error" in result:
        raise RuntimeError(result["error"])
    return result


def signed(value, bits):
    return value - (1 << bits) if value & (1 << (bits - 1)) else value


class SharedDxlServer:
    watchdog_held = False
    hold_feedback_pending = False

    def __init__(self, q3, path):
        self.q3 = q3
        self.path = path
        self.limits = {
            ident: validate_angle_range(ident, (
                q3.params.get(f"DXL_{ident}_MIN_DEG", low),
                q3.params.get(f"DXL_{ident}_MAX_DEG", high),
            ))
            for ident, (low, high) in DEFAULT_LIMITS_DEG.items()
        }
        self.last_command = None
        self._last_sample = None
        self._sample_time = 0.0
        self.enabled = False
        self.fault = None
        self.owner = None
        if os.path.exists(path):
            try:
                request(path, "sample")
            except (OSError, ValueError):
                os.unlink(path)
            else:
                raise RuntimeError("another shared Dynamixel owner is running")
        outer = self

        class Handler(socketserver.StreamRequestHandler):
            def handle(self):
                self.connection.settimeout(1.0)
                try:
                    message = json.loads(self.rfile.readline(16384))
                    with outer.q3.io_lock:
                        result = outer.dispatch(message)
                except CorruptSyncRead as exc:
                    result = dict(error=str(exc), error_code="ee_sync_read_corrupt")
                except Exception as exc:
                    result = dict(error=str(exc))
                try:
                    self.wfile.write((json.dumps(result) + "\n").encode())
                except (BrokenPipeError, ConnectionResetError):
                    pass

        self.server = socketserver.ThreadingUnixStreamServer(path, Handler)
        self.server.daemon_threads = True
        os.chmod(path, 0o600)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.watch = threading.Thread(target=self.watchdog, daemon=True)
        self.closed = False
        self.watch.start()

    def _check_read(self, comm, error, operation):
        from dynamixel_sdk import COMM_RX_CORRUPT, COMM_RX_TIMEOUT

        device_crc = comm == self.q3._comm_success and error == DYNAMIXEL_CRC_ERROR
        if device_crc or (comm in (COMM_RX_CORRUPT, COMM_RX_TIMEOUT) and error == 0):
            raise CorruptSyncRead(
                f"{operation} failed: communication={comm}, error={error}",
                device_crc=device_crc,
            )
        self.q3._check(comm, error, operation)

    def _read_register(self, ident, address, size):
        read = getattr(self.q3.packet, f"read{size}ByteTxRx")
        value, comm, error = read(self.q3.port, ident, address)
        self._check_read(comm, error, f"EE ID{ident} read {address}")
        return value

    def _discard_corrupt_read(self):
        time.sleep(0.003)
        self.q3.port.ser.reset_input_buffer()

    def read(self, ident, address, size):
        for attempt in range(READ_ATTEMPTS):
            try:
                return self._read_register(ident, address, size)
            except CorruptSyncRead as exc:
                if attempt + 1 == READ_ATTEMPTS:
                    message = f"{exc}; exhausted {READ_ATTEMPTS} read attempts"
                    if exc.device_crc:
                        raise RuntimeError(message) from exc
                    raise CorruptSyncRead(message) from exc
                self._discard_corrupt_read()

    def write(self, ident, address, value, size):
        write = getattr(self.q3.packet, f"write{size}ByteTxRx")
        value = int(value)
        # EE writes also set absolute register values. A duplicate identical
        # write cannot add travel; retry only the corrupt status response.
        for attempt in range(3):
            comm, error = write(self.q3.port, ident, address, value)
            if comm == self.q3._comm_success and not error:
                return
            if comm == -3002 and not error and attempt < 2:
                self.q3.port.clearPort()
                time.sleep(0.003)
                continue
            self.q3._check(comm, error, f"EE ID{ident} write {address}")
        raise RuntimeError(f"EE ID{ident} write {address} failed after retries")

    def sample(self):
        if (
            self._last_sample is not None
            and time.monotonic() - self._sample_time < 0.02
        ):
            return dict(self._last_sample, fault=self.fault, watchdog_held=self.watchdog_held,
                        hold_feedback_pending=self.hold_feedback_pending)
        self._last_sample = None
        if not hasattr(self, "models"):
            models = {}
            for ident in (2, 3, 4):
                model = self.read(ident, 0, 2)
                if model != (1120 if ident == 2 else 1020):
                    raise RuntimeError(f"unverified model ID{ident}={model}")
                models[ident] = model
            self.models = models
        retry_reason = None
        device_crc_seen = False
        for attempt in range(READ_ATTEMPTS):
            try:
                axes = self._sample_axes()
            except CorruptSyncRead as exc:
                retry_reason = str(exc)
                device_crc_seen |= exc.device_crc
                self._discard_corrupt_read()
                if attempt + 1 == READ_ATTEMPTS:
                    if device_crc_seen:
                        raise RuntimeError(
                            f"{exc}; exhausted {READ_ATTEMPTS} EE telemetry attempts"
                        ) from exc
                    raise
            else:
                self._last_sample = dict(
                    axes=axes, fault=self.fault, sync_read_retries=attempt,
                    watchdog_held=self.watchdog_held,
                        hold_feedback_pending=self.hold_feedback_pending,
                    read_retry_reason=retry_reason,
                )
                self._sample_time = time.monotonic()
                return self._last_sample

    def _sample_axes(self):
        from dynamixel_sdk import GroupSyncRead

        group = GroupSyncRead(self.q3.port, self.q3.packet, 126, 21)
        for ident in self.models:
            group.addParam(ident)
        self._check_read(group.txPacket(), 0, "EE sync read request")
        # GroupSyncRead.rxPacket() omits the status error byte in the Python SDK.
        # Check each reply before trusting any of its measurement bytes.
        telemetry = {}
        for ident in self.models:
            data, comm, error = self.q3.packet.readRx(self.q3.port, ident, 21)
            self._check_read(comm, error, f"EE ID{ident} sync read 126")
            if len(data) != 21:
                raise RuntimeError(f"EE ID{ident} missing sync read")
            telemetry[ident] = bytes(data)
        result = []
        for ident, data in telemetry.items():
            hardware_error = self._read_register(ident, 70, 1)
            if hardware_error:
                raise RuntimeError(f"ID{ident} hardware error={hardware_error}")
            current, velocity, position = struct.unpack_from("<hiI", data)
            voltage, temperature = struct.unpack_from("<HB", data, 18)
            result.append(
                dict(
                    id=ident,
                    model=self.models[ident],
                    degree=position * 360 / 4096,
                    current_ma=current * 2.69,
                    velocity_deg_s=velocity * 0.229 * 6,
                    temperature_c=temperature,
                    voltage_v=voltage * 0.1,
                )
            )
        return result

    def write_goals(self, degrees):
        from dynamixel_sdk import GroupSyncWrite

        group = GroupSyncWrite(self.q3.port, self.q3.packet, 116, 4)
        for ident, angle in zip((2, 3, 4), degrees):
            tick = round(angle * 4096 / 360)
            group.addParam(ident, [(tick >> shift) & 255 for shift in (0, 8, 16, 24)])
        result = group.txPacket()
        self.q3._check(result, 0, "EE sync goal write")

    def hold(self):
        self.write_goals([self.read(ident, 132, 4) * 360 / 4096 for ident in (2, 3, 4)])
        self.enabled = False

    def hold_after_command_loss(self):
        self.enabled = False
        try:
            self.hold()
        except CorruptSyncRead:
            self.hold_feedback_pending = True
            raise

    def dispatch(self, message):
        op = message["op"]
        if op == "sample":
            return self.sample()
        owner = message.get("owner")
        if not isinstance(owner, str) or not owner:
            raise ValueError("EE owner required")
        if self.owner not in (None, owner):
            raise RuntimeError("EE command owner conflict")
        self.owner = owner
        if op == "stop":
            if self.hold_feedback_pending:
                raise CorruptSyncRead("EE measured hold is pending fresh feedback")
            self.hold_after_command_loss()
            return dict(held=True)
        if self.fault:
            raise RuntimeError(self.fault)
        if op == "recover_hold":
            if self.enabled:
                raise RuntimeError("EE commands must stop before feedback recovery")
            self._last_sample = None
            axes = self.sample()["axes"]
            ticks = []
            for axis in axes:
                ident = axis["id"]
                tick = round(axis["degree"] * 4096 / 360)
                if not 0 <= tick < 4096 or self.read(ident, 64, 1) != 1:
                    raise RuntimeError(f"EE ID{ident} lost torque or position; initialize again")
                ticks.append(tick)
            self.write_goals([tick * 360 / 4096 for tick in ticks])
            for axis, tick in zip(axes, ticks):
                if abs(self.read(axis["id"], 116, 4) - tick) > 1:
                    raise RuntimeError(f"EE ID{axis['id']} measured hold did not verify")
            self.hold_feedback_pending = False
            self.watchdog_held = True
            self._last_sample = None
            return dict(held=True)
        if self.hold_feedback_pending:
            raise CorruptSyncRead("EE measured hold is pending fresh feedback")
        if op == "enable":
            # Mode 5 provides a current cap for both fingers. Preserve current
            # position before enabling, and never enable q3 through this API.
            self.sample()
            cap = float(message["current_cap_ma"])
            if not math.isfinite(cap) or not 0 < cap <= 500:
                raise ValueError("invalid EE current cap")
            speed = float(message.get("speed_deg_s", 3.0))
            if not math.isfinite(speed) or not 0 < speed <= 20:
                raise ValueError("invalid EE speed")
            acceleration = message.get("profile_acceleration_deg_s2")
            profile_acceleration = 2
            if acceleration is not None:
                acceleration = float(acceleration)
                if not math.isfinite(acceleration) or not 0 < acceleration <= 200:
                    raise ValueError("invalid EE profile acceleration")
                # Register 108 uses 214.577 rev/min² per unit in velocity-based mode.
                profile_acceleration = max(1, round(acceleration / 21.4577))
            held_degrees = []
            for ident in (2, 3, 4):
                desired = 3 if ident == 2 else 5
                if self.read(ident, 64, 1) and self.read(ident, 11, 1) != desired:
                    raise RuntimeError(
                        "EE mode change requires explicit torque OFF preparation"
                    )
                if acceleration is not None and self.read(ident, 10, 1) & 0x04:
                    raise RuntimeError(f"EE ID{ident} needs a velocity-based profile")
            for ident in (2, 3, 4):
                desired = 3 if ident == 2 else 5
                if self.read(ident, 11, 1) != desired:
                    self.write(ident, 11, desired, 1)
                if ident != 2:
                    self.write(
                        ident, 102, min(round(cap / 2.69), self.read(ident, 38, 2)), 2
                    )
                # Profile Velocity is quantized in 0.229 rpm = 1.374 deg/s
                # steps. Round up so the hardware profile does not cap the
                # software trajectory below its requested speed.
                profile_velocity = max(1, math.ceil(speed / (0.229 * 6)))
                self.write(ident, 112, profile_velocity, 4)
                self.write(ident, 108, profile_acceleration, 4)
                present = self.read(ident, 132, 4)
                if not 0 <= present < 4096:
                    raise RuntimeError(f"EE ID{ident} position {present} outside encoder range")
                self.write(ident, 116, present, 4)
                held_degrees.append(present * 360 / 4096)
                self.write(ident, 64, 1, 1)
            self.enabled = True
            self.watchdog_held = False
            self.last_command = time.monotonic()
            return dict(enabled=True, degrees=held_degrees)
        if op == "set_current":
            if not self.enabled:
                raise ValueError("enable EE before changing current")
            cap = float(message["current_cap_ma"])
            if not math.isfinite(cap) or not 0 < cap <= 500:
                raise ValueError("invalid EE current cap")
            requested_raw = max(1, round(cap / 2.69))
            applied = []
            for ident in (3, 4):
                # Keep each servo below its own hardware Current Limit register.
                hardware_limit = self.read(ident, 38, 2)
                if hardware_limit <= 0:
                    raise RuntimeError(f"EE ID{ident} has invalid hardware current limit={hardware_limit}")
                goal_raw = min(requested_raw, hardware_limit)
                self.write(ident, 102, goal_raw, 2)
                applied.append(goal_raw * 2.69)
            self.last_command = time.monotonic()
            return dict(
                requested_current_ma=cap,
                applied_current_ma=min(applied),
                finger_current_ma=applied,
            )
        if op not in ("move", "home_step", "keepalive") or not self.enabled:
            raise ValueError("enable EE before move")
        if op == "keepalive":
            self.last_command = time.monotonic()
            return dict(accepted=True)
        angles = message["degrees"]
        if len(angles) != 3 or not all(math.isfinite(v) for v in angles):
            raise ValueError("invalid EE angles")
        measured = self.sample()["axes"]
        if op == "home_step":
            # Homing steps may remain outside the software limits while
            # returning an axis to range. Never write an outward step, even
            # if telemetry changed by a count since the caller sampled it.
            home = message["home_degrees"]
            if len(home) != 3 or not all(
                self.limits[axis["id"]][0] <= target <= self.limits[axis["id"]][1]
                for axis, target in zip(measured, home)
            ):
                raise ValueError("invalid EE home angles")
            safe_angles = []
            for axis, angle, target in zip(measured, angles, home):
                current = axis["degree"]
                if not 0 <= current <= MAX_ENCODER_ANGLE_DEG:
                    raise RuntimeError(f"EE ID{axis['id']} position outside encoder range")
                lower, upper = sorted((current, target))
                safe_angles.append(max(lower, min(angle, upper)))
            self.write_goals(safe_angles)
            self.last_command = time.monotonic()
            return dict(accepted=True, degrees=safe_angles)
        for axis, angle in zip(measured, angles):
            low, high = self.limits[axis["id"]]
            current = axis["degree"]
            inside = low <= angle <= high
            recovering = (
                current < low
                and current <= angle <= high
                or current > high
                and low <= angle <= current
            )
            if not (inside or recovering):
                raise ValueError(f"EE ID{axis['id']} target {angle:.2f} deg outside "
                                 f"{low:g}..{high:g} deg at measured {current:.2f} deg")
        self.write_goals(angles)
        self.last_command = time.monotonic()
        return dict(accepted=True)

    def watchdog(self):
        while not self.closed:
            time.sleep(0.05)
            if self.enabled and time.monotonic() - self.last_command > 0.6:
                try:
                    with self.q3.io_lock:
                        if self.enabled and time.monotonic() - self.last_command > 0.6:
                            self.hold_after_command_loss()
                            self.watchdog_held = True
                except CorruptSyncRead:
                    # The next fresh sample can confirm a hold without enabling
                    # torque or replaying a previous goal.
                    pass
                except Exception as exc:
                    self.fault = "EE watchdog hold failed: " + str(exc)

    def close(self):
        with self.q3.io_lock:
            if self.enabled:
                self.hold()
            self.closed = True
        self.server.shutdown()
        self.server.server_close()
        if os.path.exists(self.path):
            os.unlink(self.path)
