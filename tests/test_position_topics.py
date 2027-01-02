"""Tests for the generated position topics + TFRef links (schema 3.0-bag).

Position lives OUT of the Object snapshots: the model derives stored topics
under /mviz/tf/<id>[/n] (declared in /mviz/meta with full TopicInfo,
flagged "generated") and the object links to them by address through
TFRef records on /mviz/objects/<id>/tf. Object messages are
written only on change (born/label/parent/state/geometry), so high-rate
position updates do not inflate the /mviz/objects stream.
"""

import pytest
from rosbags.rosbag1 import Reader

from missionviz import BagReader, read_bag, write_bag
from missionviz.model import (EphemerisPosition, MissionObject, Recording,
                              RelativePosition, State)

EPOCH = "2026-01-01T00:00:00Z"


def _counts(path):
    counts = {}
    with Reader(str(path)) as r:
        for conn, _t, _raw in r.messages():
            counts[conn.topic] = counts.get(conn.topic, 0) + 1
    return counts


def _rec_with_position_updates():
    """One object, 10 high-rate position updates + a deactivation."""
    rec = Recording("t", EPOCH, 100.0)
    veh = MissionObject("vehicle", "Vehicle")
    veh.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0),
                                                     object_id="vehicle"))
    for i in range(1, 10):
        veh.add_snapshot(float(i), position=EphemerisPosition((6.4e6 + i, 0.0, 0.0),
                                                              object_id="vehicle"))
    veh.add_snapshot(50.0, state=State.DEACTIVATED)
    rec.add_object(veh)
    return rec


def test_position_only_updates_emit_no_object_message(tmp_path):
    path = tmp_path / "t.bag"
    write_bag(path, _rec_with_position_updates().to_dict())
    counts = _counts(path)
    # Object messages: born + deactivation only — the 9 position-only updates
    # produced NO Object message (on-change writing).
    assert counts["/mviz/objects"] == 2
    # every position sample is stored in the generated topic
    assert counts["/mviz/tf/vehicle"] == 10
    # one TFRef link record at the segment start time
    assert counts["/mviz/objects/vehicle/tf"] == 1


def test_generated_topic_declared_with_topic_info(tmp_path):
    path = tmp_path / "t.bag"
    write_bag(path, _rec_with_position_updates().to_dict())
    d = read_bag(path)
    gen = [t for t in d["topics"] if t.get("generated")]
    assert [t["path"] for t in gen] == ["/mviz/tf/vehicle"]
    assert gen[0]["type"] == "ephemeris"
    assert (gen[0]["t_start"], gen[0]["t_end"]) == (0.0, 9.0)  # real TopicInfo window
    veh = next(o for o in d["objects"] if o["id"] == "vehicle")
    assert veh["tf_refs"] == {"t": [0.0], "topics": ["/mviz/tf/vehicle"]}
    assert all("position" not in s for s in veh["samples"])


def test_from_dict_rebuilds_position_series(tmp_path):
    """Recording.from_dict joins the linked generated topics back into the
    canonical position series (the import API is unchanged for users)."""
    path = tmp_path / "t.bag"
    write_bag(path, _rec_with_position_updates().to_dict())
    rec = Recording.from_dict(read_bag(path))
    veh = rec.object("vehicle")
    assert len(veh.position_samples) == 10
    assert all(isinstance(p, EphemerisPosition) for _, p in veh.position_samples)
    assert veh.position_samples[3][1].position == (6.4e6 + 3, 0.0, 0.0)
    # on-change snapshots survived: born + deactivation
    assert [s.t for s in veh.snapshots] == [0.0, 50.0]
    assert veh.snapshots[1].state == State.DEACTIVATED


def test_kind_switch_derives_one_topic_per_segment(tmp_path):
    rec = Recording("t", EPOCH, 100.0)
    veh = MissionObject("vehicle", "Vehicle")
    veh.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0), object_id="vehicle"))
    veh.add_snapshot(10.0, position=RelativePosition("station", "vehicle", (0.0, 0.0, 5.0)))
    veh.add_snapshot(20.0, position=EphemerisPosition((6.5e6, 0.0, 0.0), object_id="vehicle"))
    rec.add_object(veh)
    st = MissionObject("station", "Station")
    st.add_snapshot(0.0, position=EphemerisPosition((6.3e6, 0.0, 0.0), object_id="station"))
    rec.add_object(st)
    path = tmp_path / "t.bag"
    write_bag(path, rec.to_dict())
    d = read_bag(path)
    gen = [t["path"] for t in d["topics"] if t.get("generated")]
    assert gen == ["/mviz/tf/vehicle", "/mviz/tf/vehicle/2",
                   "/mviz/tf/vehicle/3", "/mviz/tf/station"]
    veh_d = next(o for o in d["objects"] if o["id"] == "vehicle")
    assert veh_d["tf_refs"] == {
        "t": [0.0, 10.0, 20.0],
        "topics": ["/mviz/tf/vehicle", "/mviz/tf/vehicle/2",
                   "/mviz/tf/vehicle/3"],
    }
    bag = BagReader(path)
    assert bag.catalog["parse_errors"] == []
    vv = next(o for o in bag.catalog["objects"] if o["id"] == "vehicle")
    assert [s["kind"] for s in vv["tf_segments"]] == ["ephemeris", "relative_state",
                                                            "ephemeris"]
    bag.close()


def test_abstract_object_has_no_tf_topic(tmp_path):
    rec = Recording("t", EPOCH, 100.0)
    net = MissionObject("net", "Network")
    net.add_snapshot(0.0)                      # abstract: no position ever
    rec.add_object(net)
    path = tmp_path / "t.bag"
    write_bag(path, rec.to_dict())
    d = read_bag(path)
    assert not [t for t in d["topics"] if t.get("generated")]
    # abstract objects carry one empty-address TFRef record at born (marks
    # "no main TF" and anchors the object order) — but no generated topic
    assert d["objects"][0]["tf_refs"] == {"t": [0.0], "topics": [""]}
    bag = BagReader(path)
    net_c = next(o for o in bag.catalog["objects"] if o["id"] == "net")
    assert net_c["abstract"] is True and net_c["tf_topic"] is None
    assert bag.catalog["parse_errors"] == []
    bag.close()


def test_unlinked_generated_topic_is_reported(tmp_path):
    """A generated TF topic no object main-links or connects as a sub-TF is a
    user error: reported in plain text, information ignored."""
    rec = _rec_with_position_updates().to_dict()
    rec["topics"].append({
        "path": "/mviz/tf/ghost", "name": "position", "type": "ephemeris",
        "units": "m,m/s,m/s^2", "frame": "ECEF", "t_start": 0.0, "t_end": 1.0,
        "const": False, "interp": "", "max_points": 0, "generated": True,
        "series": {"t": [0.0], "x": [1.0], "y": [0.0], "z": [0.0],
                   "vx": [0.0], "vy": [0.0], "vz": [0.0],
                   "ax": [0.0], "ay": [0.0], "az": [0.0],
                   "qw": [1.0], "qx": [0.0], "qy": [0.0], "qz": [0.0],
                   "wx": [0.0], "wy": [0.0], "wz": [0.0],
                   **{f"cov{i}": [0.0] for i in range(36)}}})
    path = tmp_path / "t.bag"
    write_bag(path, rec)
    bag = BagReader(path)
    errs = bag.catalog["parse_errors"]
    assert any("generated TF topic '/mviz/tf/ghost' is neither main-linked nor "
               "connected as a sub-TF" in e for e in errs)
    bag.close()


def test_roundtrip_byte_identical_with_tf_topics(tmp_path):
    path = tmp_path / "t.bag"
    write_bag(path, _rec_with_position_updates().to_dict())
    d = read_bag(path)
    out = tmp_path / "t2.bag"
    write_bag(out, d)
    assert out.read_bytes() == path.read_bytes()
