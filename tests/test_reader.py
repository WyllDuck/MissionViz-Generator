"""Round-trip tests for the missionviz reader (read_bag / Recording.from_bag).

The reader is the reverse direction of the translator: read a .bag back into
the recording dict / model objects, treat the information, re-generate.
These tests pin the fidelity contract:

- read → write reproduces a bag byte-for-byte (the writer is deterministic
  and the reader preserves message order, values and catalog),
- the model-level import (Recording.from_bag → generate, through the
  orchestrator rules) reproduces it too,
- format guards refuse non-MissionViz bags with clear errors,
- user errors inside a valid bag are reported in parse_errors and the
  offending information is ignored (never corrected silently).
"""

import json
from pathlib import Path

import numpy as np
import pytest
from rosbags.typesys import Stores, get_typestore as _rosbags_typestore, get_types_from_msg
from rosbags.typesys.msg import normalize_msgtype

from missionviz import (Recording, MissionObject, DataTopic, Event, Segment,
                        EphemerisPosition, RelativePosition, PrimitiveGeometry,
                        MeshGeometry, State, read_bag, write_bag)
from missionviz.translator import Rosbag
from missionviz_msgs.types import MSG_DIR, MSG_NAMES

REPO_ROOT = Path(__file__).resolve().parent.parent
DEMO_BAG = REPO_ROOT / "cases" / "launch" / "invented-ascent-multipart.bag"


# ---------------------------------------------------------------------------
# The committed demo recording: the strongest round-trip fixture
# ---------------------------------------------------------------------------

def test_demo_bag_dict_roundtrip_byte_identical(tmp_path):
    d = read_bag(DEMO_BAG)
    assert "parse_errors" not in d
    assert d["schema_version"] == "3.0-bag"
    assert (len(d["objects"]), len(d["topics"]), len(d["events"])) == (13, 73, 13)  # 62 user + 11 generated position topics

    out = tmp_path / "roundtrip.bag"
    write_bag(out, d)
    assert out.read_bytes() == DEMO_BAG.read_bytes()

    # fixpoint: reading the re-written bag gives exactly the same dict
    assert read_bag(out) == d


def test_demo_bag_model_roundtrip_byte_identical(tmp_path):
    rec = Recording.from_bag(DEMO_BAG)
    assert len(rec.objects) == 13 and len(rec.topics) == 73 and len(rec.events) == 13

    # model types survived the import (position lives in the canonical
    # position series, joined from the generated topics via the links)
    vehicle = rec.object("vehicle")
    assert isinstance(vehicle.position_samples[0][1], EphemerisPosition)
    assert isinstance(vehicle.snapshots[0].geometry, PrimitiveGeometry)
    antenna = rec.object("antenna")
    assert isinstance(antenna.position_samples[0][1], RelativePosition)
    # object tree (parent) and position/TF tree (reference_id) are distinct
    assert antenna.parent == "electronics_bay"
    assert antenna.position_samples[0][1].reference_id == "vehicle"
    telecom = rec.object("telecom_net")
    assert not telecom.position_samples  # abstract object
    assert telecom.connections  # time-varying subscriptions imported

    # through the orchestrator (all rules must accept the imported recording)
    out = tmp_path / "model-roundtrip.bag"
    rec.generate(out)
    assert out.read_bytes() == DEMO_BAG.read_bytes()


# ---------------------------------------------------------------------------
# A synthetic recording exercising every topic kind and object feature
# ---------------------------------------------------------------------------

def _synthetic_recording() -> Recording:
    rec = Recording("synthetic", "2026-03-01T14:00:00Z", 100.0)
    rec.add_segment(Segment("Ascent", 0.0, 50.0))
    rec.add_segment(Segment("Orbit", 50.0, 100.0))
    rec.add_event(Event(0.0, "liftoff", "milestone"))
    rec.add_event(Event(50.0, "separation", "milestone",
                        position=EphemerisPosition((1.0, 2.0, 3.0), object_id="vehicle")))

    t = np.arange(0.0, 100.0, 0.5)
    rec.add_topic(DataTopic("/telecom/link_quality", "scalar",
                            {"t": t, "v": np.linspace(0.0, 1.0, len(t))},
                            name="link_quality", units="dB"))
    rec.add_topic(DataTopic("/status/mode", "text",
                            {"t": [0.0, 10.0], "v": ["init", "nominal"]},
                            units="", const=False, interp="step"))
    rec.add_topic(DataTopic("/attitude/vehicle", "quaternion",
                            {"t": t, "q": np.tile([1.0, 0.0, 0.0, 0.0], (len(t), 1))},
                            frame="ecef"))
    rec.add_topic(DataTopic("/payload/matrix", "matrix",
                            {"t": [0.0, 1.0],
                             "v": [[[1.0, 2.0], [3.0, 4.0]], [[5.0, 6.0], [7.0, 8.0]]],
                             "row_labels": ["a", "b"], "column_labels": ["x", "y"]},
                            units="m"))
    rec.add_topic(DataTopic("/ephemeris/vehicle", "ephemeris",
                            {"t": t,
                             "position": np.column_stack([t, 2 * t, 3 * t]),
                             "velocity": np.ones((len(t), 3)),
                             "orientation": np.tile([1.0, 0.0, 0.0, 0.0], (len(t), 1)),
                             "frame": 1, "time_system": 0, "center_body": "EARTH",
                             "frame_id": "ecef", "object_id": "vehicle"},
                            units="m,m/s,m/s2", frame="ecef"))
    rec.add_topic(DataTopic("/tf/antenna", "relative_state",
                            {"t": t,
                             "position": np.zeros((len(t), 3)),
                             "orientation": np.tile([1.0, 0.0, 0.0, 0.0], (len(t), 1)),
                             "frame_type": 1, "reference_id": "vehicle",
                             "target_id": "antenna", "frame_id": "vehicle_body"},
                            units="m", frame="vehicle_body"))

    vehicle = MissionObject("vehicle", "Vehicle")
    vehicle.add_snapshot(0.0, position=EphemerisPosition((0.0, 0.0, 0.0), object_id="vehicle"),
                         geometry=PrimitiveGeometry("cylinder", scale=(5.0, 5.0, 20.0),
                                                   color=(0.75, 0.75, 0.75, 1.0)))
    vehicle.add_snapshot(100.0, position=EphemerisPosition((1.0, 1.0, 1.0), object_id="vehicle"),
                         state=State.DEACTIVATED)
    vehicle.set_topics(0.0, "/telecom/link_quality", "/status/mode")
    vehicle.set_topics(50.0, "/telecom/link_quality")  # subscription change
    rec.add_object(vehicle)

    antenna = MissionObject("antenna", "Antenna", parent="vehicle")
    antenna.add_snapshot(0.0, position=RelativePosition("vehicle", "antenna", (0.0, 0.0, 1.0)),
                         geometry=MeshGeometry("package://meshes/antenna.glb",
                                               scale=(0.2, 0.2, 3.0)))
    antenna.connect(0.0, "/tf/antenna")
    rec.add_object(antenna)

    net = MissionObject("telecom_net", "Telecom network")  # abstract: no position
    net.add_snapshot(0.0)
    net.add_snapshot(100.0)
    net.connect(0.0, "/telecom/link_quality")
    rec.add_object(net)
    return rec


def test_synthetic_roundtrip_all_kinds(tmp_path):
    rec = _synthetic_recording()
    bag1 = tmp_path / "synthetic.bag"
    rec.generate(bag1)

    d = read_bag(bag1)
    assert "parse_errors" not in d
    # 6 user topics + 2 generated position topics (vehicle ephemeris, antenna relative)
    assert [t["type"] for t in d["topics"]] == ["scalar", "text", "quaternion",
                                                "matrix", "ephemeris", "relative_state",
                                                "ephemeris", "relative_state"]
    assert [t.get("generated") for t in d["topics"]] == [None] * 6 + [True, True]
    assert [o["id"] for o in d["objects"]] == ["vehicle", "antenna", "telecom_net"]
    # position moved out of the snapshots into generated topics + link records
    assert all("position" not in s for o in d["objects"] for s in o["samples"])
    assert d["objects"][0]["tf_refs"] == {"t": [0.0],
                                                "topics": ["/mviz/tf/vehicle"]}
    assert d["objects"][1]["tf_refs"] == {"t": [0.0],
                                                "topics": ["/mviz/tf/antenna"]}
    # abstract: one empty-address link record at born, no generated topic
    assert d["objects"][2]["tf_refs"] == {"t": [0.0], "topics": [""]}

    # semantic spot checks against the original model data
    scalar = d["topics"][0]["series"]
    assert np.allclose(scalar["t"], rec.topics[0].series["t"], atol=1e-9)
    assert np.allclose(scalar["v"], rec.topics[0].series["v"])
    matrix = d["topics"][3]["series"]
    assert matrix["v"][0] == [[1.0, 2.0], [3.0, 4.0]]
    assert matrix["row_labels"] == ["a", "b"]
    eph = d["topics"][4]["series"]
    assert eph["frame"] == 1 and eph["center_body"] == "EARTH"  # collapsed metadata
    assert np.allclose(eph["position"][5], [2.5, 5.0, 7.5])
    vehicle = d["objects"][0]
    assert [s["state"] for s in vehicle["samples"]] == [0, 1]  # on-change: born + deactivation
    assert vehicle["connections"] == {"t": [0.0, 50.0],
                                     "topics": [["/telecom/link_quality", "/status/mode"],
                                                ["/telecom/link_quality"]]}
    assert d["objects"][1]["samples"][0]["geometry"]["mesh_resource"].endswith("antenna.glb")
    assert "payload" not in d["events"][1]
    assert d["events"][1]["position"]["type"] == "ephemeris"

    # model-level import re-generates the identical bag
    rec2 = Recording.from_dict(d)
    bag2 = tmp_path / "synthetic2.bag"
    rec2.generate(bag2)
    assert bag2.read_bytes() == bag1.read_bytes()
    assert read_bag(bag2) == d


# ---------------------------------------------------------------------------
# Format guards
# ---------------------------------------------------------------------------

def test_guard_no_meta_topic(tmp_path):
    bag = tmp_path / "plain.bag"
    with Rosbag(bag, epoch="2026-01-01T00:00:00Z") as b:
        b.append_series("/some/topic", "std_msgs/Float64", t=[0.0, 1.0], v=[1.0, 2.0])
    with pytest.raises(ValueError, match="not a MissionViz bag"):
        read_bag(bag)


def test_guard_no_objects_topic(tmp_path):
    bag = tmp_path / "no-objects.bag"
    write_bag(bag, {"name": "x", "epoch": "2026-01-01T00:00:00Z", "duration_s": 10.0,
                    "events": [], "segments": [],
                    "topics": [{"path": "/a/b", "name": "", "type": "scalar", "units": "",
                                "frame": "", "t_start": 0.0, "t_end": 1.0, "const": False,
                                "interp": "", "max_points": 0,
                                "series": {"t": [0.0, 1.0], "v": [1.0, 2.0]}}],
                    "objects": []})
    with pytest.raises(ValueError, match="no /mviz/objects"):
        read_bag(bag)


def test_guard_meta_definition_mismatch(tmp_path):
    # a bag whose /mviz/meta carries a DIFFERENT RecordingMeta definition
    # (registered instead of the standard one -> different connection md5)
    ts = _rosbags_typestore(Stores.ROS1_NOETIC)
    for name in MSG_NAMES[:-1]:
        text = (MSG_DIR / f"{name}.msg").read_text()
        ts.register(get_types_from_msg(text, normalize_msgtype(f"missionviz_msgs/{name}")))
    text = (MSG_DIR / "RecordingMeta.msg").read_text() + "string extra_field\n"
    ts.register(get_types_from_msg(text, normalize_msgtype("missionviz_msgs/RecordingMeta")))
    bag = tmp_path / "foreign-meta.bag"
    write_bag(bag, {"name": "x", "epoch": "2026-01-01T00:00:00Z", "duration_s": 10.0,
                    "events": [], "segments": [], "topics": [],
                    "objects": [{"id": "o", "label": "o", "parent": None,
                                 "samples": [{"t": 0.0, "state": 0, "position": None,
                                              "geometry": None}]}]},
              typestore=ts)
    with pytest.raises(ValueError, match="definition mismatch"):
        read_bag(bag)


# ---------------------------------------------------------------------------
# User errors inside a valid bag: reported, offending information ignored
# ---------------------------------------------------------------------------

def test_parse_errors_reported_and_ignored(tmp_path):
    bag = tmp_path / "dirty.bag"
    write_bag(bag, {
        "name": "dirty", "epoch": "2026-01-01T00:00:00Z", "duration_s": 10.0,
        "events": [], "segments": [],
        "topics": [{"path": "/a/b", "name": "", "type": "scalar", "units": "",
                    "frame": "", "t_start": 0.0, "t_end": 1.0, "const": False,
                    "interp": "", "max_points": 0,
                    "series": {"t": [0.0, 1.0], "v": [1.0, 2.0]}}],
        "objects": [{"id": "obj", "label": "Obj", "parent": None,
                     "samples": [{"t": 0.0, "state": 0, "position": None, "geometry": None},
                                 {"t": 1.0, "state": 7, "position": None, "geometry": None}],
                     "connections": {"t": [0.0],
                                     "topics": [["/a/b", "/undeclared/topic"]]}}]})
    d = read_bag(bag)
    errors = d["parse_errors"]
    assert any("invalid state 7" in e for e in errors)
    assert any("not in the bag catalog" in e for e in errors)
    # offending information ignored, rest preserved
    obj = d["objects"][0]
    assert [s["state"] for s in obj["samples"]] == [0, 0]  # previous state kept
    assert obj["connections"]["topics"] == [["/a/b"]]      # undeclared path dropped
    assert d["topics"][0]["series"]["v"] == [1.0, 2.0]


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def test_read_bag_returns_json_serializable_dict(tmp_path):
    rec = _synthetic_recording()
    bag = tmp_path / "synthetic.bag"
    rec.generate(bag)
    d = read_bag(bag)
    json.dumps(d)  # no numpy scalars leak into the recording dict
