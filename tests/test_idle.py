"""Tests for the object IDLE state (missionviz_msgs/Object.state = STATE_IDLE = 2).

Idle = alive but not drawn: an IDLE snapshot starts an idle period that ends
at the next ACTIVE/DEACTIVATED snapshot (or at the recording end). Idle does
NOT affect born/died, position topics keep emitting, and only an ACTIVE
snapshot reactivates a dead object. The catalog exposes the periods as
`objects[].idle = [[t1, t2], ...]` (key present only when non-empty).
"""

import pytest
from rosbags.rosbag1 import Reader

from missionviz import BagReader, read_bag, write_bag
from missionviz.model import (EphemerisPosition, MissionObject, Recording,
                              State)

EPOCH = "2026-01-01T00:00:00Z"


def _counts(path):
    counts = {}
    with Reader(str(path)) as r:
        for conn, _t, _raw in r.messages():
            counts[conn.topic] = counts.get(conn.topic, 0) + 1
    return counts


def _idle_rec():
    """One object: ACTIVE at 0, IDLE 10..40, ACTIVE again at 40, plus
    position samples throughout (position keeps emitting while idle)."""
    rec = Recording("idle", EPOCH, 100.0)
    obj = MissionObject("shuttle", "Shuttle")
    obj.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0), object_id="shuttle"))
    obj.add_snapshot(10.0, state=State.IDLE,
                     position=EphemerisPosition((6.41e6, 0.0, 0.0), object_id="shuttle"))
    obj.add_snapshot(25.0, position=EphemerisPosition((6.42e6, 0.0, 0.0), object_id="shuttle"))
    obj.add_snapshot(40.0, state=State.ACTIVE,
                     position=EphemerisPosition((6.43e6, 0.0, 0.0), object_id="shuttle"))
    rec.add_object(obj)
    return rec


def test_orchestrator_accepts_idle(tmp_path):
    """generate() polices the rules and writes the bag with idle states."""
    rec = _idle_rec()
    out = tmp_path / "idle.bag"
    rec.generate(out)
    assert out.exists()
    counts = _counts(out)
    # on-change Object messages: born ACTIVE, IDLE at 10, ACTIVE at 40 —
    # the position-only update at 25 produced NO Object message
    assert counts["/mviz/objects"] == 3
    # position samples keep emitting through the idle period
    assert counts["/mviz/position/shuttle"] == 4


def test_catalog_idle_periods(tmp_path):
    path = tmp_path / "idle.bag"
    write_bag(path, _idle_rec().to_dict())
    bag = BagReader(path)
    assert bag.catalog["parse_errors"] == []
    obj = next(o for o in bag.catalog["objects"] if o["id"] == "shuttle")
    assert obj["idle"] == [[10.0, 40.0]]
    assert obj["born"] == 0.0 and obj["died"] is None
    assert obj["state"] == "active"          # final state after reactivation
    assert obj["abstract"] is False
    bag.close()


def test_idle_until_recording_end(tmp_path):
    """An object still idle at the end stays not-drawn until duration_s;
    the catalog state string is "idle"."""
    rec = Recording("idle-end", EPOCH, 100.0)
    obj = MissionObject("probe", "Probe")
    obj.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0), object_id="probe"))
    obj.add_snapshot(30.0, state=State.IDLE)
    rec.add_object(obj)
    path = tmp_path / "idle-end.bag"
    write_bag(path, rec.to_dict())
    bag = BagReader(path)
    obj = next(o for o in bag.catalog["objects"] if o["id"] == "probe")
    assert obj["idle"] == [[30.0, 100.0]]     # closed at the recording end
    assert obj["state"] == "idle"
    assert obj["died"] is None                # idle never kills
    bag.close()


def test_idle_ends_at_death(tmp_path):
    """DEACTIVATED closes an open idle period at the death time."""
    rec = Recording("idle-die", EPOCH, 100.0)
    obj = MissionObject("lander", "Lander")
    obj.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0), object_id="lander"))
    obj.add_snapshot(20.0, state=State.IDLE)
    obj.add_snapshot(60.0, state=State.DEACTIVATED)
    rec.add_object(obj)
    path = tmp_path / "idle-die.bag"
    write_bag(path, rec.to_dict())
    bag = BagReader(path)
    obj = next(o for o in bag.catalog["objects"] if o["id"] == "lander")
    assert obj["idle"] == [[20.0, 60.0]]
    assert obj["died"] == 60.0 and obj["state"] == "deactivated"
    bag.close()


def test_idle_on_dead_object_ignored(tmp_path):
    """An IDLE snapshot after death changes nothing: the object stays dead
    (reactivation requires ACTIVE) and no idle period is started."""
    rec = Recording("idle-dead", EPOCH, 100.0)
    obj = MissionObject("ghost", "Ghost")
    obj.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0), object_id="ghost"))
    obj.add_snapshot(30.0, state=State.DEACTIVATED)
    obj.add_snapshot(50.0, state=State.IDLE)     # pathological input
    rec.add_object(obj)
    path = tmp_path / "idle-dead.bag"
    write_bag(path, rec.to_dict())
    bag = BagReader(path)
    obj = next(o for o in bag.catalog["objects"] if o["id"] == "ghost")
    assert obj["died"] == 30.0 and obj["state"] == "deactivated"
    assert not obj.get("idle")
    bag.close()


def test_invalid_state_still_reported(tmp_path):
    """State values outside 0/1/2 remain plain-text parse errors."""
    rec = _idle_rec().to_dict()
    rec["objects"][0]["samples"].insert(1, {"t": 5.0, "state": 7})
    path = tmp_path / "bad-state.bag"
    write_bag(path, rec)
    bag = BagReader(path)
    assert any("invalid state 7" in e for e in bag.catalog["parse_errors"])
    bag.close()


def test_idle_roundtrip_byte_identical(tmp_path):
    path = tmp_path / "idle.bag"
    write_bag(path, _idle_rec().to_dict())
    d = read_bag(path)
    samples = next(o for o in d["objects"] if o["id"] == "shuttle")["samples"]
    assert [s.get("state", 0) for s in samples] == [0, 2, 0]  # on-change states kept
    out = tmp_path / "idle2.bag"
    write_bag(out, d)
    assert out.read_bytes() == path.read_bytes()


def test_demo_satellite_idle_while_onboard():
    """The committed demo exercises idle: the satellite rides onboard until
    separation (T+520) — alive, position emitting, but not drawn."""
    from pathlib import Path
    demo = Path(__file__).resolve().parent.parent / "cases" / "launch" / "invented-ascent-multipart.bag"
    bag = BagReader(demo)
    try:
        assert bag.catalog["parse_errors"] == []
        sat = next(o for o in bag.catalog["objects"] if o["id"] == "satellite")
        assert sat["idle"] == [[0.0, 520.0]]
        assert sat["born"] == 0.0 and sat["died"] is None and sat["state"] == "active"
        # position keeps emitting through the whole idle period
        w = bag.read_window("/mviz/position/satellite", 0.0, 6000.0, 0)
        assert w["count"] == 6001
        # no other demo object is idle
        assert [o["id"] for o in bag.catalog["objects"] if o.get("idle")] == ["satellite"]
    finally:
        bag.close()
