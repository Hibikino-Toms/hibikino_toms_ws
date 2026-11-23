"""Cut command lease/replay/ownership checks without constructing motor backends."""
from types import SimpleNamespace
import json
from arm_controller_pkg.arm_controller_cut_tracker import CutTracker


def tracker():
    return SimpleNamespace(cut_active=None,cut_pending=None,cut_session=None,
        cut_stop=False,cut_seen={},cut_heartbeat=0.,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100_000_000_000)),
        harvest=SimpleNamespace(state='HARVEST_HOLD',hold_settled=3,sequence=5,ee_alive=lambda _:True))


def send(t, **updates):
    command=dict(session='ee_instance',id=1,sequence=5,kind='xy',pose=[.1,.2,.1,1.57],stamp=99.9)
    command.update(updates)
    CutTracker.cut_callback(t,SimpleNamespace(data=json.dumps(command)))


def test_busy_cut_rejects_new_commands_instead_of_queueing():
    t=tracker();send(t); accepted=t.cut_pending
    send(t,id=2)
    assert t.cut_pending is accepted and len(t.cut_seen)==1


def test_replayed_id_cannot_change_geometry():
    t=tracker();send(t)
    send(t,pose=[.3,.2,.1,1.57])
    assert t.cut_stop


def test_stale_wrong_sequence_and_unheld_commands_do_not_arm():
    t=tracker();send(t,stamp=99.)
    assert t.cut_pending is None
    send(t,sequence=4)
    assert t.cut_pending is None
    t.harvest.state='APPROACH';send(t)
    assert t.cut_pending is None


def test_exact_duplicate_renews_only_active_command_lease():
    t=tracker();send(t)
    t.cut_active,t.cut_pending=t.cut_pending,None
    send(t)
    assert t.cut_heartbeat>0 and not t.cut_stop
    t.cut_active=None
    t.cut_heartbeat=0
    send(t)
    assert t.cut_pending is None and t.cut_heartbeat==0
