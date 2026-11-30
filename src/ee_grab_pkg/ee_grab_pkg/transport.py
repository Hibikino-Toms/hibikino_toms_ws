"""Local RPC into the arm process which exclusively owns U2D2.

The server accepts only EE IDs 2..4. ID5 remains controlled by arm IK.
"""

import json
import math
import os
import socket
import socketserver
import threading
import time

LIMITS = {2: (90.0, 270.0), 3: (90.0, 190.0), 4: (170.0, 270.0)}


def request(path, operation, **fields):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(3.0 if operation == "enable" else 1.0)
        client.connect(path)
        client.sendall((json.dumps(dict(op=operation, **fields)) + "\n").encode())
        data = client.makefile("rb").readline(16384)
    result = json.loads(data)
    if "error" in result:
        raise RuntimeError(result["error"])
    return result


def signed(value, bits):
    return value - (1 << bits) if value & (1 << (bits - 1)) else value


class SharedDxlServer:
    def __init__(self, q3, path):
        self.q3 = q3
        self.path = path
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

    def read(self, ident, address, size):
        read = getattr(self.q3.packet, f"read{size}ByteTxRx")
        # A damaged status packet is never accepted as data. Retry the read
        # with a fresh request after flushing the corrupt response; persistent
        # communication errors still propagate to the existing hold/fault path.
        for attempt in range(3):
            value, comm, error = read(self.q3.port, ident, address)
            if comm == self.q3._comm_success and not error:
                return value
            if comm == -3002 and not error and attempt < 2:
                self.q3.port.clearPort()
                time.sleep(0.003)
                continue
            self.q3._check(comm, error, f"EE ID{ident} read {address}")
        raise RuntimeError(f"EE ID{ident} read {address} failed after retries")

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
            return dict(self._last_sample, fault=self.fault)
        from dynamixel_sdk import GroupSyncRead

        result = []
        if not hasattr(self, "models"):
            self.models = {}
            for ident in (2, 3, 4):
                model = self.read(ident, 0, 2)
                if model != (1120 if ident == 2 else 1020):
                    raise RuntimeError(f"unverified model ID{ident}={model}")
                self.models[ident] = model
        group = GroupSyncRead(self.q3.port, self.q3.packet, 126, 21)
        for ident in (2, 3, 4):
            group.addParam(ident)
        status = group.txRxPacket()
        if status != self.q3._comm_success:
            raise RuntimeError(f"EE sync read failed {status}")
        for ident in (2, 3, 4):
            if not group.isAvailable(ident, 126, 21):
                raise RuntimeError("EE missing sync read")
            error = self.read(ident, 70, 1)
            if error:
                raise RuntimeError(f"ID{ident} hardware error={error}")
            result.append(
                dict(
                    id=ident,
                    model=self.models[ident],
                    degree=group.getData(ident, 132, 4) * 360 / 4096,
                    current_ma=signed(group.getData(ident, 126, 2), 16) * 2.69,
                    velocity_deg_s=signed(group.getData(ident, 128, 4), 32) * 0.229 * 6,
                    temperature_c=group.getData(ident, 146, 1),
                    voltage_v=group.getData(ident, 144, 2) * 0.1,
                )
            )
        self._last_sample = dict(axes=result, fault=self.fault)
        self._sample_time = time.monotonic()
        return self._last_sample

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
            self.hold()
            return dict(held=True)
        if self.fault:
            raise RuntimeError(self.fault)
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
            held_degrees = []
            for ident in (2, 3, 4):
                desired = 3 if ident == 2 else 5
                if self.read(ident, 64, 1) and self.read(ident, 11, 1) != desired:
                    raise RuntimeError(
                        "EE mode change requires explicit torque OFF preparation"
                    )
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
                self.write(ident, 108, 2, 4)
                present = self.read(ident, 132, 4)
                if not 0 <= present < 4096:
                    raise RuntimeError(f"EE ID{ident} position {present} outside encoder range")
                self.write(ident, 116, present, 4)
                held_degrees.append(present * 360 / 4096)
                self.write(ident, 64, 1, 1)
            self.enabled = True
            self.last_command = time.monotonic()
            return dict(enabled=True, degrees=held_degrees)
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
                LIMITS[axis["id"]][0] <= target <= LIMITS[axis["id"]][1]
                for axis, target in zip(measured, home)
            ):
                raise ValueError("invalid EE home angles")
            safe_angles = []
            for axis, angle, target in zip(measured, angles, home):
                current = axis["degree"]
                if not 0 <= current <= 4095 * 360 / 4096:
                    raise RuntimeError(f"EE ID{axis['id']} position outside encoder range")
                lower, upper = sorted((current, target))
                safe_angles.append(max(lower, min(angle, upper)))
            self.write_goals(safe_angles)
            self.last_command = time.monotonic()
            return dict(accepted=True, degrees=safe_angles)
        for axis, angle in zip(measured, angles):
            low, high = LIMITS[axis["id"]]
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
                            self.hold()
                            self.fault = (
                                "EE command lease expired; explicit restart required"
                            )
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
