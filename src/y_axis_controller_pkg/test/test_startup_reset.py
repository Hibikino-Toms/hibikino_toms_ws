"""Check which Y faults the launch-time reset may clear."""

import pytest

from y_axis_controller_pkg import startup_reset


@pytest.mark.parametrize(("fault", "moving", "new_pulses_after_clear", "error"), [
    ("UNCOMMANDED_SPEED_PULSES", False, False, None),
    ("NONE", False, False, None),
    ("NO_SPEED_PULSES", False, False, "refused"),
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
