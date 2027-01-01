"""Tests for BagReader — the shared lazy serving reader (missionviz.reader).

BagReader is the instance the MissionViz backend loads a .bag into and serves
the frontend from: catalog/objects/events/connections eagerly, topic series
windows and raw message text lazily. These tests pin its contract on
synthetic bags; the MissionViz app repo's suite pins the full endpoint
behavior on top of it.

Fixtures are built through the model API (Recording/MissionObject/...): the
model derives the stored generated position topics (/mviz/position/<id>[/n])
and the PositionRef link records at to_dict() time, exactly like user code.
"""

from pathlib import Path

import numpy as np
import pytest

from missionviz import BagReader, read_bag, write_bag
from missionviz.model import (DataTopic, EphemerisPosition, Event,
                              MissionObject, PrimitiveGeometry,
                              RelativePosition, Recording, Segment, State)
from missionviz.translator import Rosbag

EPOCH = "2026-01-01T00:00:00Z"


def _base_model():
    """A small valid schema-3.0 recording (model API)."""
    rec = Recording("t", EPOCH, 100.0)
    rec.add_segment(Segment("s1", 0.0, 50.0))
    rec.add_event(Event(10.0, "ev", "imported"))
    rec.add_topic(DataTopic("/propulsion/thrust", "scalar",
                            {"t": [0.0, 50.0, 100.0], "v": [0.0, 2.2e6, 0.0]},
                            name="thrust", units="N"))
    rec.add_topic(DataTopic("/telecom/link", "scalar",
                            {"t": [0.0, 100.0], "v": [-80.0, -75.0]},
                            name="link", units="dB"))
    veh = MissionObject("vehicle", "Vehicle")
    veh.add_snapshot(0.0,
                     position=EphemerisPosition((6.4e6, 0.0, 0.0),
                                                velocity=(0.0, 7500.0, 0.0),
                                                object_id="vehicle"),
                     geometry=PrimitiveGeometry("cylinder", scale=(2.0, 2.0, 20.0),
                                                 color=(0.8, 0.8, 0.9, 1.0)))
    veh.add_snapshot(80.0, state=State.DEACTIVATED)
    veh.set_topics(0.0, "/propulsion/thrust", "/telecom/link")
    rec.add_object(veh)
    net = MissionObject("net", "Network", parent="vehicle")
    net.add_snapshot(0.0)                     # abstract: no position
    net.set_topics(0.0, "/telecom/link")
    rec.add_object(net)
    return rec


def base_rec():
    """The same recording as a recording dict (the write_bag input shape)."""
    return _base_model().to_dict()


def write(tmp_path, rec, name="t.bag"):
    path = tmp_path / name
    write_bag(path, rec)
    return path


def test_catalog_shape_and_meta(tmp_path):
    bag = BagReader(write(tmp_path, base_rec()))
    cat = bag.catalog
    assert cat["schema_version"] == "3.0-bag"
    assert cat["parse_errors"] == []
    # 2 user topics + 1 generated position topic (vehicle ephemeris)
    assert [t["path"] for t in cat["topics"]] == ["/propulsion/thrust",
                                                  "/telecom/link",
                                                  "/mviz/position/vehicle"]
    assert [t.get("generated") for t in cat["topics"]] == [None, None, True]
    veh = next(o for o in cat["objects"] if o["id"] == "vehicle")
    assert veh["born"] == 0.0 and veh["died"] == 80.0 and veh["state"] == "deactivated"
    assert veh["position_topic"] == "/mviz/position/vehicle"
    assert veh["position_type"] == "ephemeris"
    assert veh["position_refs"] == {"t": [0.0], "topics": ["/mviz/position/vehicle"]}
    assert veh["geometry"]["type_name"] == "cylinder"
    assert veh["topics"] == ["/propulsion/thrust", "/telecom/link"]
    net = next(o for o in cat["objects"] if o["id"] == "net")
    assert net["abstract"] is True and net["position_topic"] is None
    assert net["parent"] == "vehicle"
    assert "payload" not in cat["events"][0]
    m = bag.meta()
    assert (m["n_objects"], m["n_topics"], m["n_events"], m["n_errors"]) == (2, 3, 1, 0)
    bag.close()


def test_lazy_window_read_and_decimation(tmp_path):
    rec = base_rec()
    rec["topics"][0]["series"] = {"t": list(range(101)), "v": [float(i) for i in range(101)]}
    bag = BagReader(write(tmp_path, rec))
    win = bag.read_window("/propulsion/thrust", 10.0, 60.0, 0)
    assert win["count"] == 51 and list(win["columns"]["t"]) == list(range(10, 61))
    dec = bag.read_window("/propulsion/thrust", 0.0, 100.0, 10)
    assert dec["count"] == 101                      # count is the full window size
    assert len(dec["columns"]["t"]) == 10           # columns are decimated
    with pytest.raises(KeyError):
        bag.read_window("/nope", 0.0, 1.0, 0)
    bag.close()


def test_generated_position_topic_window(tmp_path):
    """Object position is served as an ordinary stored topic window."""
    bag = BagReader(write(tmp_path, base_rec()))
    win = bag.read_window("/mviz/position/vehicle", 0.0, 100.0, 0)
    assert win["ros_type"] == "missionviz_msgs/EphemerisSample"
    assert win["count"] == 1
    assert list(win["columns"]["x"]) == [6.4e6]
    assert list(win["columns"]["vy"]) == [7500.0]
    bag.close()


def test_raw_message_text(tmp_path):
    bag = BagReader(write(tmp_path, base_rec()))
    txt = bag.read_topic_text("/telecom/link")
    assert txt["count"] == 2 and txt["ros_type"] == "std_msgs/Float64"
    assert "# topic: /telecom/link" in txt["text"] and "data:" in txt["text"]
    one = bag.read_topic_message("/telecom/link", 100.0)
    assert one["t"] == 100.0 and "data: -75.0" in one["text"]
    with pytest.raises(KeyError):
        bag.read_topic_message("/telecom/link", 33.0)
    bag.close()


def test_parse_errors_reported_and_ignored(tmp_path):
    rec = base_rec()
    rec["objects"].append({"id": "orphan", "parent": "ghost", "samples": [{"t": 0.0}]})
    rec["objects"][0]["connections"] = {"t": [0.0], "topics": [["/nope/missing", "/telecom/link"]]}
    bag = BagReader(write(tmp_path, rec))
    errs = bag.catalog["parse_errors"]
    assert any("unknown parent 'ghost'" in e for e in errs)
    assert any("'/nope/missing'" in e for e in errs)
    orphan = next(o for o in bag.catalog["objects"] if o["id"] == "orphan")
    assert orphan["parent"] is None          # link ignored, treated as root
    veh = next(o for o in bag.catalog["objects"] if o["id"] == "vehicle")
    assert veh["topics"] == ["/telecom/link"]  # bad path skipped
    bag.close()


def test_invalid_state_and_position_link(tmp_path):
    """User errors are reported in plain text and the information ignored."""
    rec = base_rec()
    veh = rec["objects"][0]
    veh["samples"].insert(1, {"t": 5.0, "state": 7})       # invalid state value
    veh["position_refs"]["t"].append(6.0)                  # link at an undeclared topic
    veh["position_refs"]["topics"].append("/nope/pos")
    bag = BagReader(write(tmp_path, rec))
    errs = bag.catalog["parse_errors"]
    assert any("invalid state 7" in e for e in errs)
    assert any("position link points at undeclared topic '/nope/pos'" in e for e in errs)
    bag.close()


def test_format_guards(tmp_path):
    plain = tmp_path / "plain.bag"
    with Rosbag(str(plain), epoch=EPOCH) as b:
        b.append("/some/topic", 0.0, msg_type="std_msgs/Float64", fields={"data": 1.0})
    with pytest.raises(ValueError, match="not a MissionViz bag"):
        BagReader(plain)

    no_objects = tmp_path / "no-objects.bag"
    rec = base_rec()
    rec["objects"] = []
    write_bag(no_objects, rec)
    with pytest.raises(ValueError, match="no /mviz/objects"):
        BagReader(no_objects)


def test_diff_and_counts(tmp_path):
    a = BagReader(write(tmp_path, base_rec(), "a.bag"))
    rec = base_rec()
    rec["objects"].append({"id": "new_obj", "samples": [{"t": 0.0}]})
    rec["topics"].append({
        "path": "/electrical/battery", "name": "battery", "type": "scalar", "units": "V",
        "frame": "", "t_start": 0.0, "t_end": 100.0, "const": False, "interp": "",
        "max_points": 0, "series": {"t": [0.0], "v": [28.0]}})
    b = BagReader(write(tmp_path, rec, "b.bag"))
    d = a.diff(b)
    assert d["changed"] is True
    assert d["added_objects"] == ["new_obj"]
    assert d["added_topics"] == ["/electrical/battery"]
    assert a.topic_counts()["/telecom/link"] == 2
    assert a.etag("k").endswith("-k")
    a.close()
    b.close()


# ---------------------------------------------------------------------------
# Mid-stream position kind / reference frame changes (ISS approach scenario)
# ---------------------------------------------------------------------------

def _kind_switch_model():
    """A visiting vehicle that switches ephemeris -> relative -> ephemeris,
    plus a reference-parent change inside the relative phase."""
    rec = Recording("switch", EPOCH, 100.0)
    station = MissionObject("station", "Station")
    station.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0),
                                                         object_id="station"))
    rec.add_object(station)
    tug = MissionObject("tug", "Tug")
    tug.add_snapshot(0.0, position=EphemerisPosition((6.45e6, 0.0, 0.0),
                                                    object_id="tug"))
    rec.add_object(tug)
    vv = MissionObject("visiting_vehicle", "Visiting vehicle")
    vv.add_snapshot(0.0, position=EphemerisPosition((6.5e6, 0.0, 0.0),      # cruise (absolute)
                                                    object_id="visiting_vehicle"))
    vv.add_snapshot(40.0, position=RelativePosition("station", "visiting_vehicle",
                                                   (0.0, 0.0, 100.0)))       # approach
    vv.add_snapshot(60.0, position=RelativePosition("station", "visiting_vehicle",
                                                   (0.0, 0.0, 10.0)))
    vv.add_snapshot(70.0, position=RelativePosition("tug", "visiting_vehicle",
                                                   (0.0, 0.0, 5.0)))         # reference switch
    vv.add_snapshot(90.0, position=EphemerisPosition((6.6e6, 0.0, 0.0),      # departure
                                                    object_id="visiting_vehicle"))
    rec.add_object(vv)
    return rec


def test_position_kind_switching_segments(tmp_path):
    bag = BagReader(write(tmp_path, _kind_switch_model().to_dict(), "switch.bag"))
    assert bag.catalog["parse_errors"] == []  # kind switches are legal now
    vv = next(o for o in bag.catalog["objects"] if o["id"] == "visiting_vehicle")
    segs = vv["position_segments"]
    assert [s["kind"] for s in segs] == ["ephemeris", "relative_state", "relative_state", "ephemeris"]
    assert [s["topic"] for s in segs] == [
        "/mviz/position/visiting_vehicle",
        "/mviz/position/visiting_vehicle/2",
        "/mviz/position/visiting_vehicle/3",
        "/mviz/position/visiting_vehicle/4",
    ]
    assert segs[1]["reference_id"] == "station" and segs[2]["reference_id"] == "tug"
    assert (segs[1]["t0"], segs[1]["t1"]) == (40.0, 60.0)
    # single-value fields describe the first segment
    assert vv["position_type"] == "ephemeris"
    assert vv["position_topic"] == "/mviz/position/visiting_vehicle"
    # the object links to one generated topic per segment, at segment start times
    assert vv["position_refs"] == {
        "t": [0.0, 40.0, 70.0, 90.0],
        "topics": ["/mviz/position/visiting_vehicle",
                   "/mviz/position/visiting_vehicle/2",
                   "/mviz/position/visiting_vehicle/3",
                   "/mviz/position/visiting_vehicle/4"],
    }
    # every position sample is served, each segment with its own message type
    counts = []
    for s in segs:
        w = bag.read_window(s["topic"], 0.0, 100.0, 0)
        counts.append(w["count"])
        want = ("missionviz_msgs/EphemerisSample" if s["kind"] == "ephemeris"
                else "missionviz_msgs/RelativeState")
        assert w["ros_type"] == want
    assert counts == [1, 2, 1, 1] and sum(counts) == 5  # all 5 position samples served
    bag.close()


def test_kind_switch_roundtrip_byte_identical(tmp_path):
    """The import API preserves per-segment kinds; re-writing reproduces the bag."""
    path = write(tmp_path, _kind_switch_model().to_dict(), "switch.bag")
    d = read_bag(path)
    vv = next(o for o in d["objects"] if o["id"] == "visiting_vehicle")
    refs = vv["position_refs"]
    types = {t["path"]: t["type"] for t in d["topics"]}
    assert [types[a] for a in refs["topics"]] == ["ephemeris", "relative_state",
                                                 "relative_state", "ephemeris"]
    assert refs["t"] == [0.0, 40.0, 70.0, 90.0]
    assert all("position" not in s for s in vv["samples"])  # position is not in snapshots
    out = tmp_path / "switch2.bag"
    write_bag(out, d)
    assert out.read_bytes() == path.read_bytes()


def test_diff_detects_position_mode_change(tmp_path):
    a = BagReader(write(tmp_path, base_rec(), "a.bag"))
    rec = _base_model()
    rec.object("vehicle").add_snapshot(
        50.0, position=RelativePosition("ground", "vehicle", (0.0, 0.0, 1.0)))
    b = BagReader(write(tmp_path, rec.to_dict(), "b.bag"))
    d = a.diff(b)
    assert d["changed"] is True
    assert [c["object"] for c in d["changed_objects"]] == ["vehicle"]
    a.close()
    b.close()
