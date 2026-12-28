"""Tests for BagReader — the shared lazy serving reader (missionviz.reader).

BagReader is the instance the MissionViz backend loads a .bag into and serves
the frontend from: catalog/objects/events/connections eagerly, topic series
windows and raw message text lazily. These tests pin its contract on
synthetic bags; the MissionViz app repo's suite pins the full endpoint
behavior on top of it.
"""

from pathlib import Path

import numpy as np
import pytest

from missionviz import BagReader, write_bag
from missionviz.translator import Rosbag, meta_fields, object_fields
from missionviz_msgs.bagio import OBJECTS_TOPIC, connections_topic

EPOCH = "2026-01-01T00:00:00Z"


def base_rec():
    """A small valid schema-3.0 recording dict."""
    return {
        "name": "t", "epoch": EPOCH, "duration_s": 100.0,
        "segments": [{"name": "s1", "t_start": 0.0, "t_end": 50.0}],
        "events": [{"t": 10.0, "name": "ev", "kind": "imported", "payload": {"k": 1}}],
        "topics": [
            {"path": "/propulsion/thrust", "name": "thrust", "type": "scalar",
             "units": "N", "frame": "", "t_start": 0.0, "t_end": 100.0,
             "const": False, "interp": "", "max_points": 0,
             "series": {"t": [0.0, 50.0, 100.0], "v": [0.0, 2.2e6, 0.0]}},
            {"path": "/telecom/link", "name": "link", "type": "scalar",
             "units": "dB", "frame": "", "t_start": 0.0, "t_end": 100.0,
             "const": False, "interp": "", "max_points": 0,
             "series": {"t": [0.0, 100.0], "v": [-80.0, -75.0]}},
        ],
        "objects": [
            {"id": "vehicle", "label": "Vehicle", "parent": None,
             "samples": [
                 {"t": 0.0, "state": 0,
                  "position": {"type": "ephemeris", "position": [6.4e6, 0.0, 0.0],
                               "velocity": [0.0, 7500.0, 0.0], "frame": 1,
                               "frame_id": "ecef", "object_id": "vehicle"},
                  "geometry": {"type": "cylinder", "scale": [2.0, 2.0, 20.0],
                               "color": [0.8, 0.8, 0.9, 1.0]}},
                 {"t": 80.0, "state": 1},
             ],
             "connections": {"t": [0.0], "topics": [["/propulsion/thrust", "/telecom/link"]]}},
            {"id": "net", "label": "Network", "parent": "vehicle",
             "samples": [{"t": 0.0}],  # abstract: no position
             "connections": {"t": [0.0], "topics": [["/telecom/link"]]}},
        ],
    }


def write(tmp_path, rec, name="t.bag"):
    path = tmp_path / name
    write_bag(path, rec)
    return path


def test_catalog_shape_and_meta(tmp_path):
    bag = BagReader(write(tmp_path, base_rec()))
    cat = bag.catalog
    assert cat["schema_version"] == "3.0-bag"
    assert cat["parse_errors"] == []
    assert [t["path"] for t in cat["topics"]] == ["/propulsion/thrust", "/telecom/link"]
    veh = next(o for o in cat["objects"] if o["id"] == "vehicle")
    assert veh["born"] == 0.0 and veh["died"] == 80.0 and veh["state"] == "deactivated"
    assert veh["position_topic"] == "/mviz/objects/vehicle/position"
    assert veh["position_type"] == "ephemeris"
    assert veh["geometry"]["type_name"] == "cylinder"
    assert veh["topics"] == ["/propulsion/thrust", "/telecom/link"]
    net = next(o for o in cat["objects"] if o["id"] == "net")
    assert net["abstract"] is True and net["position_topic"] is None
    assert net["parent"] == "vehicle"
    assert cat["events"][0]["payload"] == {"k": 1}
    m = bag.meta()
    assert (m["n_objects"], m["n_topics"], m["n_events"], m["n_errors"]) == (2, 2, 1, 0)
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


def test_virtual_position_topic_window(tmp_path):
    bag = BagReader(write(tmp_path, base_rec()))
    win = bag.read_window("/mviz/objects/vehicle/position", 0.0, 100.0, 0)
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


def test_invalid_state_and_position_kind(tmp_path):
    rec = base_rec()
    path = tmp_path / "bad.bag"
    with Rosbag(str(path), epoch=EPOCH) as b:
        b.append("/mviz/meta", 0.0, latching=True,
                 msg_type="missionviz_msgs/RecordingMeta", fields=meta_fields(rec))
        for obj in rec["objects"]:
            for s in obj["samples"]:
                b.append(OBJECTS_TOPIC, float(s["t"]),
                         msg_type="missionviz_msgs/Object", fields=object_fields(obj, s))
        b.append(OBJECTS_TOPIC, 5.0, msg_type="missionviz_msgs/Object",
                 fields={"id": "vehicle", "state": 7})
        b.append(OBJECTS_TOPIC, 6.0, msg_type="missionviz_msgs/Object",
                 fields={"id": "vehicle", "position_kind": 9})
        for t in rec["topics"]:
            b.append_series(t["path"], "std_msgs/Float64",
                            t=t["series"]["t"], v=t["series"]["v"])
    bag = BagReader(path)
    errs = bag.catalog["parse_errors"]
    assert any("invalid state 7" in e for e in errs)
    assert any("invalid position_kind 9" in e for e in errs)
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

def _kind_switch_rec():
    """A visiting vehicle that switches ephemeris -> relative -> ephemeris,
    plus a reference-parent change inside the relative phase."""
    def eph(t, x):
        return {"t": t, "state": 0, "geometry": None,
                "position": {"type": "ephemeris", "position": [x, 0.0, 0.0],
                             "frame": 1, "frame_id": "ecef", "object_id": "visiting_vehicle"}}
    def rel(t, ref, z):
        return {"t": t, "state": 0, "geometry": None,
                "position": {"type": "relative", "reference_id": ref,
                             "target_id": "visiting_vehicle", "frame_type": 1,
                             "frame_id": f"{ref}_body", "position": [0.0, 0.0, z],
                             "velocity": [0.0, 0.0, 0.0], "orientation": [1.0, 0.0, 0.0, 0.0]}}
    return {
        "name": "switch", "epoch": EPOCH, "duration_s": 100.0,
        "events": [], "segments": [],
        "topics": [],
        "objects": [
            {"id": "station", "label": "Station", "parent": None,
             "samples": [{"t": 0.0, "state": 0, "geometry": None,
                          "position": {"type": "ephemeris", "position": [6.4e6, 0.0, 0.0],
                                       "frame": 1, "frame_id": "ecef", "object_id": "station"}}]},
            {"id": "tug", "label": "Tug", "parent": None,
             "samples": [{"t": 0.0, "state": 0, "geometry": None,
                          "position": {"type": "ephemeris", "position": [6.45e6, 0.0, 0.0],
                                       "frame": 1, "frame_id": "ecef", "object_id": "tug"}}]},
            {"id": "visiting_vehicle", "label": "Visiting vehicle", "parent": None,
             "samples": [eph(0.0, 6.5e6),          # cruise (absolute)
                         rel(40.0, "station", 100.0),   # approach, relative to station
                         rel(60.0, "station", 10.0),
                         rel(70.0, "tug", 5.0),         # reference parent changes mid-stream
                         eph(90.0, 6.6e6)]},            # departure (absolute again)
        ],
    }


def test_position_kind_switching_segments(tmp_path):
    bag = BagReader(write(tmp_path, _kind_switch_rec(), "switch.bag"))
    assert bag.catalog["parse_errors"] == []  # kind switches are legal now
    vv = next(o for o in bag.catalog["objects"] if o["id"] == "visiting_vehicle")
    segs = vv["position_segments"]
    assert [s["kind"] for s in segs] == ["ephemeris", "relative_state", "relative_state", "ephemeris"]
    assert [s["topic"] for s in segs] == [
        "/mviz/objects/visiting_vehicle/position",
        "/mviz/objects/visiting_vehicle/position/2",
        "/mviz/objects/visiting_vehicle/position/3",
        "/mviz/objects/visiting_vehicle/position/4",
    ]
    assert segs[1]["reference_id"] == "station" and segs[2]["reference_id"] == "tug"
    assert (segs[1]["t0"], segs[1]["t1"]) == (40.0, 60.0)
    # single-value fields describe the first segment
    assert vv["position_type"] == "ephemeris"
    assert vv["position_topic"] == "/mviz/objects/visiting_vehicle/position"
    # every snapshot is served, each segment with its own message type
    counts = []
    for s in segs:
        w = bag.read_window(s["topic"], 0.0, 100.0, 0)
        counts.append(w["count"])
        want = ("missionviz_msgs/EphemerisSample" if s["kind"] == "ephemeris"
                else "missionviz_msgs/RelativeState")
        assert w["ros_type"] == want
    assert counts == [1, 2, 1, 1] and sum(counts) == 5  # all 5 snapshots served
    bag.close()


def test_kind_switch_roundtrip_byte_identical(tmp_path):
    """The import API preserves per-sample kinds; re-writing reproduces the bag."""
    from missionviz import read_bag
    path = write(tmp_path, _kind_switch_rec(), "switch.bag")
    d = read_bag(path)
    kinds = [(s["t"], (s["position"] or {}).get("type"))
             for s in d["objects"][2]["samples"]]
    assert [k for _, k in kinds] == ["ephemeris", "relative", "relative", "relative", "ephemeris"]
    out = tmp_path / "switch2.bag"
    write_bag(out, d)
    assert out.read_bytes() == path.read_bytes()


def test_diff_detects_position_mode_change(tmp_path):
    a = BagReader(write(tmp_path, base_rec(), "a.bag"))
    rec = base_rec()
    rec["objects"][0]["samples"].append(
        {"t": 50.0, "state": 0, "geometry": None,
         "position": {"type": "relative", "reference_id": "ground", "target_id": "vehicle",
                      "frame_type": 1, "frame_id": "ground_body", "position": [0.0, 0.0, 1.0],
                      "velocity": [0.0, 0.0, 0.0], "orientation": [1.0, 0.0, 0.0, 0.0]}})
    b = BagReader(write(tmp_path, rec, "b.bag"))
    d = a.diff(b)
    assert d["changed"] is True
    assert [c["object"] for c in d["changed_objects"]] == ["vehicle"]
    a.close()
    b.close()
