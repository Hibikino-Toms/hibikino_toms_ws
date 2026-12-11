"""Check which Y faults the launch-time reset may clear."""

import pytest
from types import SimpleNamespace

from y_axis_controller_pkg import startup_reset


@pytest.mark.parametrize(("fault", "moving", "new_pulses_after_clear", "error"), [
    ("UNCOMMANDED_SPEED_PULSES", False, False, None),
    ("NONE", False, False, None),
    ("NO_SPEED_PULSES", False, False, "refused"),
    ("HOME_SWITCH_RELEASED_BEFORE_SETTLE", False, False, "refused"),
    ("UNCOMMANDED_SPEED_PULSES", True, False, "timed out"),
    ("UNCOMMANDED_SPEED_PULSES", False, True, "interrupted"),
])
def test_startup_reset_requires_stopped_disabled_reports(
        monkeypatch, fault, moving, new_pulses_after_clear, error):
    now = 0.0

    def advance(seconds):
        nonlocal now
        now += seconds

    monkeypatch.setattr(startup_reset.time, "monotonic", lambda: now)
    monkeypatch.setattr(startup_reset.time, "sleep", advance)

    class Pico:
        cfg = {"settle_sec": 0.2, "startup_timeout_sec": 3.0}
        configured = True
        clear_sent_at = None

        def tick(self, stamp):
            cleared = self.clear_sent_at is not None
            # A STOPPING packet followed by IDLE, with repeated cached device stamps.
            stopping = stamp < 0.2
            index = int(round(stamp * 1000)) // 100
            pulses = 2402 + (index if moving else 0) + int(cleared and new_pulses_after_clear)
            return dict(
                phase=4 if stopping else 0, enabled=False, direction=0,
                received=stamp, device_stamp_ms=100 * index, pulses=pulses,
                fault="NONE" if cleared else fault,
                reason="FAULT_CLEARED_DISABLED" if cleared else "DISABLED",
            )

        def send(self, command):
            assert command == "YCLEAR" and self.clear_sent_at is None
            self.clear_sent_at = now

    pico = Pico()
    if error is None:
        assert startup_reset.reset_startup_fault(pico) == fault
        assert pico.clear_sent_at >= 0.7 - 1e-9
        assert now - pico.clear_sent_at >= 0.5
    else:
        with pytest.raises(RuntimeError, match=error):
            startup_reset.reset_startup_fault(pico)
        assert (pico.clear_sent_at is not None) == new_pulses_after_clear


@pytest.mark.parametrize(("active_at", "expected_commands", "error"), [
    (None, ["YCLEAR"], None),
    (0.3, [], "lower limit is active"),
    (0.8, ["YCLEAR"], "lower limit became active"),
])
def test_home_switch_recovery_clears_only_with_released_switch(
        monkeypatch, active_at, expected_commands, error):
    fault = "HOME_SWITCH_RELEASED_BEFORE_SETTLE"
    commands = []

    def reports(*_):
        for i in range(20):
            stamp = i / 10
            yield dict(enabled=False, phase=0, direction=0, pulses=1197, received=stamp,
                       limit_active=active_at is not None and stamp >= active_at,
                       fault="NONE" if commands else fault,
                       reason="FAULT_CLEARED_DISABLED" if commands else "DISABLED")

    monkeypatch.setattr(startup_reset, "fresh_reports", reports)
    backend = SimpleNamespace(cfg=dict(settle_sec=.2, startup_timeout_sec=3.), send=commands.append)
    if error is None:
        assert startup_reset.reset_startup_fault(backend, recover_home_switch=True) == fault
    else:
        with pytest.raises(RuntimeError, match=error):
            startup_reset.reset_startup_fault(backend, recover_home_switch=True)
    assert commands == expected_commands


@pytest.mark.parametrize("travel_pulses", [0, 9])
def test_explicit_no_speed_probe_checks_command_and_pulses(travel_pulses):
    commands = []
    pico = SimpleNamespace(
        cfg=dict(jog_max_pulses=12, settle_sec=.2, reversal_rest_sec=5.),
        send=commands.append,
    )
    probe = startup_reset.YDriveProbe(pico, 41, 0.)
    disabled = dict(enabled=False, phase=0, direction=0, fault="NO_SPEED_PULSES",
                    pulses=123, reason="DISABLED", command_id=40, last_direction=-1,
                    reversal_remaining_sec=0., limit_active=False)

    def report(stamp, **changes):
        return probe.step({**disabled, **changes, "device_stamp_ms": round(stamp * 1000)}, stamp)

    assert not report(0.)
    assert not report(.4)
    assert not commands
    assert not report(.6)
    assert commands == ["YCLEAR"]
    assert not report(.7, fault="NONE", reason="FAULT_CLEARED_DISABLED")
    assert not report(.8, fault="NONE", reason="ENABLED_NO_GOAL", enabled=True)
    assert commands == ["YCLEAR", "YARM", "YJOG,41,-1,400"]
    assert not report(.9, fault="NONE", reason="JOG_COMPLETE_SETTLING", enabled=True)
    done = dict(fault="NONE", reason="JOG_COMPLETE_SETTLING", enabled=True,
                command_id=41, pulses=123 + travel_pulses)
    if travel_pulses:
        assert not report(1., **done)
        assert commands[-1] == "YDISARM"
        assert report(1.4, fault="NONE", pulses=123 + travel_pulses, command_id=41)
    else:
        with pytest.raises(RuntimeError, match="could not verify travel"):
            report(1., **done)
        assert commands[-1] == "YJOG,41,-1,400"
