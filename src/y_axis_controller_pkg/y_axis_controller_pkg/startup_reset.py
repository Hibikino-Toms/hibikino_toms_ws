"""Clear manual-movement pulse faults during a stopped, disabled startup."""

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


def reset_startup_fault(backend):
    still_sec = max(0.5, float(backend.cfg["settle_sec"]))
    deadline = time.monotonic() + backend.cfg["startup_timeout_sec"] + 2 * still_sec + 1.0
    reports = fresh_reports(backend, deadline)
    still_since = None
    pulses = None
    for state in reports:
        fault = state["fault"]
        if fault not in ("NONE", "UNCOMMANDED_SPEED_PULSES"):
            raise RuntimeError(f"Y startup reset refused for fault {fault}")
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
    args = parser.parse_args()
    try:
        tracking = yaml.safe_load(args.tracking_config.read_text(encoding="utf-8"))
        backend = SerialBackend(validate_config(tracking["y_stage_tracking"]))
        try:
            fault = reset_startup_fault(backend)
        finally:
            backend.close()
    except (OSError, RuntimeError, TypeError, ValueError, KeyError, yaml.YAMLError) as exc:
        print(f"Y startup reset failed: {exc}", file=sys.stderr)
        return 1
    print(f"Y startup reset confirmed: previous fault={fault}, axis stopped and disabled", flush=True)
    return 0
