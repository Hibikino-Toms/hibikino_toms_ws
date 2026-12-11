"""Clear supported faults on a stopped axis and optionally verify a bounded jog."""

import argparse
import sys
import time
from pathlib import Path

import yaml

from .backend import SerialBackend, validate_config


def fresh_reports(backend, deadline):
    previous_stamp = None
    while time.monotonic() < deadline:
        state = backend.tick(time.monotonic())
        if backend.configured and state is not None:
            stamp = state["device_stamp_ms"]
            if previous_stamp is None or 0 < (stamp - previous_stamp) % (2**32) < 2**31:
                previous_stamp = stamp
                yield state
        time.sleep(0.02)


def stopped_and_disabled(state):
    return not state["enabled"] and state["direction"] == 0 and state["phase"] == 0


class YDriveProbe:
    """One explicit recovery attempt, completed with the axis disabled."""

    def __init__(self, backend, command_id, now):
        if backend.cfg["jog_max_pulses"] > 12:
            raise ValueError("Y recovery probe requires a jog limit of 12 pulses or less")
        self.backend = backend
        self.command_id = command_id
        self.state = "wait_disabled"
        self.stable_since = None
        self.pulses = None
        self.previous_stamp = None
        self.direction = None
        self.deadline = now + backend.cfg["reversal_rest_sec"] + 5.0

    def step(self, report, now):
        if now >= self.deadline:
            raise RuntimeError(f"Y drive recovery timed out in {self.state}")
        if report is None:
            return False
        stamp = report["device_stamp_ms"]
        if self.previous_stamp is not None and not 0 < (stamp - self.previous_stamp) % (2**32) < 2**31:
            return False
        self.previous_stamp = stamp
        fault = report["fault"]
        if fault != "NONE" and not (self.state in ("wait_disabled", "wait_clear") and fault == "NO_SPEED_PULSES"):
            raise RuntimeError(f"Y drive recovery stopped by {fault}")
        pulses = report["pulses"]
        idle = report["phase"] == 0 and report["direction"] == 0
        disabled = stopped_and_disabled(report)
        if self.state == "wait_disabled":
            if not disabled:
                self.stable_since = None
            elif self.stable_since is None or self.pulses != pulses:
                self.stable_since, self.pulses = now, pulses
            elif now - self.stable_since >= max(.5, self.backend.cfg["settle_sec"]):
                self.backend.send("YCLEAR")
                self.state = "wait_clear"
        elif self.state == "wait_clear":
            if not disabled or pulses != self.pulses:
                raise RuntimeError("Y moved while clearing the fault")
            if fault == "NONE" and report["reason"] == "FAULT_CLEARED_DISABLED":
                self.backend.send("YARM")
                self.state = "wait_arm"
        elif self.state == "wait_arm":
            if pulses != self.pulses or not idle:
                raise RuntimeError("Y moved before the commanded recovery jog")
            if report["enabled"]:
                self.direction = 1 if report["limit_active"] else -1
                if report["last_direction"] != self.direction and report["reversal_remaining_sec"] > 0:
                    return False
                self.backend.send(f"YJOG,{self.command_id},{self.direction},400")
                self.state = "wait_jog"
        elif self.state == "wait_jog":
            if report["command_id"] == self.command_id and idle:
                delta = (pulses - self.pulses) % (2**32)
                if (not report["enabled"] or report["reason"] != "JOG_COMPLETE_SETTLING"
                        or not 2 <= delta < 2**31 or report["limit_active"]):
                    raise RuntimeError("Y recovery jog could not verify travel and a released limit switch")
                self.backend.send("YDISARM")
                self.state = "wait_final_stop"
        elif self.state == "wait_final_stop":
            return disabled and report["reason"] == "DISABLED"
        return False


def probe_startup_no_speed(backend):
    deadline = time.monotonic() + backend.cfg["startup_timeout_sec"] + backend.cfg["reversal_rest_sec"] + 6.0
    probe = None
    for state in fresh_reports(backend, deadline):
        if probe is None:
            if state["fault"] != "NO_SPEED_PULSES":
                return False
            probe = YDriveProbe(backend, int(time.time() * 1000) % 1000000000 + 1, time.monotonic())
        if probe.step(state, time.monotonic()):
            return True
    raise RuntimeError("Y recovery probe did not finish")


def reset_startup_fault(backend, *, recover_home_switch=False):
    still_sec = max(0.5, float(backend.cfg["settle_sec"]))
    deadline = time.monotonic() + backend.cfg["startup_timeout_sec"] + 2 * still_sec + 1.0
    reports = fresh_reports(backend, deadline)
    home_switch_fault = "HOME_SWITCH_RELEASED_BEFORE_SETTLE"
    allowed_faults = {"NONE", "UNCOMMANDED_SPEED_PULSES"}
    if recover_home_switch:
        allowed_faults.add(home_switch_fault)
    require_released_switch = False
    still_since = None
    pulses = None
    for state in reports:
        fault = state["fault"]
        if fault not in allowed_faults:
            raise RuntimeError(f"Y startup reset refused for fault {fault}")
        if fault == home_switch_fault:
            require_released_switch = True
        if require_released_switch and state["limit_active"]:
            raise RuntimeError(f"Y startup reset refused for {home_switch_fault}: lower limit is active")
        if not stopped_and_disabled(state):
            still_since = None
            continue
        if still_since is None or state["pulses"] != pulses:
            pulses = state["pulses"]
            still_since = state["received"]
        elif state["received"] - still_since >= still_sec:
            break
    else:
        raise RuntimeError("Y startup reset timed out waiting for a stationary disabled axis")

    backend.send("YCLEAR")
    confirmed_at = None
    for state in reports:
        if require_released_switch and state["limit_active"]:
            raise RuntimeError("Y startup reset interrupted: lower limit became active")
        if state["pulses"] != pulses or not stopped_and_disabled(state):
            raise RuntimeError("Y startup reset interrupted by movement or an unsettled axis")
        if state["reason"] == "FAULT_CLEARED_DISABLED" and state["fault"] == "NONE":
            if confirmed_at is None:
                confirmed_at = state["received"]
            elif state["received"] - confirmed_at >= still_sec:
                return fault
        elif confirmed_at is not None or state["fault"] not in ("NONE", fault):
            raise RuntimeError(f"Y fault after startup reset: {state['fault']} ({state['reason']})")
    raise RuntimeError("Y startup reset acknowledgement or stationary confirmation timed out")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tracking_config", type=Path)
    parser.add_argument("--recover-no-speed", action="store_true")
    parser.add_argument("--recover-home-switch", action="store_true")
    args = parser.parse_args()
    try:
        tracking = yaml.safe_load(args.tracking_config.read_text(encoding="utf-8"))
        backend = SerialBackend(validate_config(tracking["y_stage_tracking"]))
        try:
            if args.recover_no_speed and probe_startup_no_speed(backend):
                fault = "NO_SPEED_PULSES (bounded jog verified)"
            else:
                fault = reset_startup_fault(backend, recover_home_switch=args.recover_home_switch)
        finally:
            backend.close()
    except (OSError, RuntimeError, TypeError, ValueError, KeyError, yaml.YAMLError) as exc:
        print(f"Y startup reset failed: {exc}", file=sys.stderr)
        return 1
    print(f"Y startup reset confirmed: previous fault={fault}, axis stopped and disabled", flush=True)
    return 0
