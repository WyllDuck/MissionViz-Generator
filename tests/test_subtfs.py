"""Tests for sub-TFs (schema 3.0-bag): frames with no object of their own,
connected to an object through its topics list (MissionObject.add_tf).

Sub-TFs live in the global /mviz/tf/<name> namespace (no object id — they are
not any object's main TF), are declared in /mviz/meta with full TopicInfo
(flagged generated + tf="sub" in the catalog), and are drawn on the map as
small frame markers resolved through the TF graph.
"""

import pytest

from missionviz import BagReader, MissionVizOrchestrator, RuleViolationError
from missionviz import read_bag, write_bag
from missionviz.model import (EphemerisPosition, MissionObject, Recording,
                              RelativePosition)

EPOCH = "2026-01-01T00:00:00Z"


def _heatshield_rec():
    """Vehicle (real object, ephemeris main TF) + heatshield (real object,
    relative main TF) carrying two sensor sub-TFs (temperature + pressure)."""
    rec = Recording("t", EPOCH, 100.0)
    veh = MissionObject("vehicle", "Vehicle")
    veh.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0),
                                                     object_id="vehicle"))
    rec.add_object(veh)
    shield = MissionObject("heatshield", "Heatshield", parent="vehicle")
    shield.add_snapshot(0.0, position=RelativePosition("vehicle", "heatshield",
                                                       (0.0, 0.0, 2.0)))
    shield.add_tf("temp_sensor", RelativePosition("heatshield", "temp_sensor",
                                                  (0.5, 0.0, 0.0)))
    shield.add_tf("pressure_sensor",
                  [(0.0, RelativePosition("heatshield", "pressure_sensor",
                                          (0.0, 0.5, 0.0))),
                   (50.0, RelativePosition("heatshield", "pressure_sensor",
                                           (0.0, 0.6, 0.0)))],
                  t_start=0.0, t_end=100.0)
    rec.add_object(shield)
    return rec


def test_add_tf_generates_stored_topic_and_connection(tmp_path):
    path = tmp_path / "t.bag"
    write_bag(path, _heatshield_rec().to_dict())
    d = read_bag(path)
    paths = {t["path"] for t in d["topics"]}
    # sub-TF topics are stored like main TFs, in the global /mviz/tf/ namespace
    assert "/mviz/tf/temp_sensor" in paths
    assert "/mviz/tf/pressure_sensor" in paths
    gen = {t["path"]: t for t in d["topics"] if t.get("generated")}
    assert gen["/mviz/tf/temp_sensor"]["type"] == "relative_state"
    # the connection is recorded on the object's topics list
    shield = next(o for o in d["objects"] if o["id"] == "heatshield")
    conn_paths = {p for paths in shield["connections"]["topics"] for p in paths}
    assert "/mviz/tf/temp_sensor" in conn_paths
    assert "/mviz/tf/pressure_sensor" in conn_paths


def test_catalog_marks_main_and_sub_tfs(tmp_path):
    path = tmp_path / "t.bag"
    write_bag(path, _heatshield_rec().to_dict())
    bag = BagReader(path)
    cat = bag.catalog
    tf_flags = {t["path"]: t.get("tf") for t in cat["topics"]
                if t["path"].startswith("/mviz/tf/")}
    assert tf_flags["/mviz/tf/vehicle"] == "main"
    assert tf_flags["/mviz/tf/heatshield"] == "main"
    assert tf_flags["/mviz/tf/temp_sensor"] == "sub"
    assert tf_flags["/mviz/tf/pressure_sensor"] == "sub"
    shield = next(o for o in cat["objects"] if o["id"] == "heatshield")
    assert shield["sub_tfs"] == [
        {"path": "/mviz/tf/pressure_sensor", "name": "pressure_sensor"},
        {"path": "/mviz/tf/temp_sensor", "name": "temp_sensor"},
    ] or shield["sub_tfs"] == [
        {"path": "/mviz/tf/temp_sensor", "name": "temp_sensor"},
        {"path": "/mviz/tf/pressure_sensor", "name": "pressure_sensor"},
    ]
    veh = next(o for o in cat["objects"] if o["id"] == "vehicle")
    assert "sub_tfs" not in veh
    assert cat["parse_errors"] == []
    bag.close()


def test_subtf_segmented_on_description_change(tmp_path):
    """A sub-TF whose position description changes mid-recording is stored as
    one topic per segment, like a main TF."""
    rec = Recording("t", EPOCH, 100.0)
    veh = MissionObject("vehicle", "Vehicle")
    veh.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0),
                                                     object_id="vehicle"))
    rec.add_object(veh)
    shield = MissionObject("heatshield", "Heatshield")
    shield.add_snapshot(0.0, position=RelativePosition("vehicle", "heatshield",
                                                       (0.0, 0.0, 2.0)))
    shield.add_tf("boom", [(0.0, RelativePosition("heatshield", "boom", (1.0, 0.0, 0.0))),
                           (50.0, EphemerisPosition((6.4e6, 1.0, 0.0),
                                                    object_id="boom"))])
    rec.add_object(shield)
    path = tmp_path / "t.bag"
    write_bag(path, rec.to_dict())
    d = read_bag(path)
    paths = {t["path"] for t in d["topics"]}
    assert "/mviz/tf/boom" in paths
    assert "/mviz/tf/boom/2" in paths
    bag = BagReader(path)
    shield_cat = next(o for o in bag.catalog["objects"] if o["id"] == "heatshield")
    names = {s["name"] for s in shield_cat["sub_tfs"]}
    assert names == {"boom"}
    assert bag.catalog["parse_errors"] == []
    bag.close()


def test_main_tf_cannot_be_connected_as_subtf(tmp_path):
    """Connecting another object's main TF through a topics list is a user
    error: reported in plain text, the connection is ignored."""
    rec = _heatshield_rec()
    veh = next(o for o in rec.objects if o.id == "vehicle")
    veh.connect(10.0, "/mviz/tf/heatshield")  # heatshield's MAIN tf
    path = tmp_path / "t.bag"
    write_bag(path, rec.to_dict())
    bag = BagReader(path)
    errs = bag.catalog["parse_errors"]
    assert any("is the main TF of object 'heatshield'" in e for e in errs)
    veh_cat = next(o for o in bag.catalog["objects"] if o["id"] == "vehicle")
    connected = {p for paths in veh_cat["connections"]["topics"] for p in paths}
    assert "/mviz/tf/heatshield" not in connected
    bag.close()


def test_roundtrip_byte_identical_with_subtfs(tmp_path):
    path = tmp_path / "t.bag"
    write_bag(path, _heatshield_rec().to_dict())
    d = read_bag(path)
    out = tmp_path / "t2.bag"
    write_bag(out, d)
    assert out.read_bytes() == path.read_bytes()


def test_from_dict_rebuilds_subtf_specs(tmp_path):
    """read_bag -> Recording.from_dict -> to_dict reproduces the same
    generated sub-TF topics (deterministic paths + segmentation)."""
    path = tmp_path / "t.bag"
    write_bag(path, _heatshield_rec().to_dict())
    rec2 = Recording.from_dict(read_bag(path))
    d1 = read_bag(path)
    d2 = rec2.to_dict()
    gen1 = sorted(t["path"] for t in d1["topics"] if t.get("generated"))
    gen2 = sorted(t["path"] for t in d2["topics"] if t.get("generated"))
    assert gen1 == gen2
    assert "/mviz/tf/temp_sensor" in gen2
    out = tmp_path / "t2.bag"
    write_bag(out, d2)
    assert out.read_bytes() == path.read_bytes()


def test_shared_subtf_emitted_once(tmp_path):
    """Two objects connected to the same sub-TF: the stored topic is emitted
    once (dedup by path), both objects list it in their sub_tfs."""
    rec = Recording("t", EPOCH, 100.0)
    for oid in ("vehicle", "boat"):
        o = MissionObject(oid, oid.title())
        o.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0),
                                                       object_id=oid))
        o.add_tf("shared_frame", RelativePosition(oid, "shared_frame", (1.0, 0.0, 0.0)))
        rec.add_object(o)
    path = tmp_path / "t.bag"
    d = rec.to_dict()
    gen_paths = [t["path"] for t in d["topics"] if t.get("generated")]
    assert gen_paths.count("/mviz/tf/shared_frame") == 1
    write_bag(path, d)
    bag = BagReader(path)
    for oid in ("vehicle", "boat"):
        obj = next(o for o in bag.catalog["objects"] if o["id"] == oid)
        assert any(s["path"] == "/mviz/tf/shared_frame" for s in obj["sub_tfs"])
    bag.close()


def test_tfrule_rejects_duplicate_and_colliding_names(tmp_path):
    rec = Recording("t", EPOCH, 100.0)
    veh = MissionObject("vehicle", "Vehicle")
    veh.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0),
                                                     object_id="vehicle"))
    rec.add_object(veh)
    a = MissionObject("a", "A")
    a.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0), object_id="a"))
    a.add_tf("dup", RelativePosition("a", "dup", (1.0, 0.0, 0.0)))
    rec.add_object(a)
    b = MissionObject("b", "B")
    b.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0), object_id="b"))
    b.add_tf("dup", RelativePosition("b", "dup", (1.0, 0.0, 0.0)))  # duplicate
    b.add_tf("vehicle", RelativePosition("b", "vehicle", (1.0, 0.0, 0.0)))  # collides
    rec.add_object(b)
    with pytest.raises(RuleViolationError) as exc:
        rec.generate(tmp_path / "t.bag")
    msg = str(exc.value)
    assert "duplicate sub-TF name" in msg
    assert "collides with object id" in msg


def test_tfrule_rejects_out_of_bounds_samples(tmp_path):
    rec = Recording("t", EPOCH, 100.0)
    veh = MissionObject("vehicle", "Vehicle")
    veh.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0),
                                                     object_id="vehicle"))
    veh.add_tf("bad", [(0.0, RelativePosition("vehicle", "bad", (1.0, 0.0, 0.0))),
                       (200.0, RelativePosition("vehicle", "bad", (2.0, 0.0, 0.0)))])
    rec.add_object(veh)
    with pytest.raises(RuleViolationError) as exc:
        rec.generate(tmp_path / "t.bag")
    assert "outside the recording" in str(exc.value)


def test_position_rule_subtf_reference_validation(tmp_path):
    """A sub-TF relative position may reference another sub-TF frame, but not
    an unknown frame."""
    rec = Recording("t", EPOCH, 100.0)
    veh = MissionObject("vehicle", "Vehicle")
    veh.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0),
                                                     object_id="vehicle"))
    veh.add_tf("base_frame", RelativePosition("vehicle", "base_frame", (1.0, 0.0, 0.0)))
    veh.add_tf("tip_frame", RelativePosition("base_frame", "tip_frame", (0.5, 0.0, 0.0)))
    rec.add_object(veh)
    rec.generate(tmp_path / "ok.bag")  # sub-TF referencing a sub-TF: valid

    bad = Recording("t", EPOCH, 100.0)
    v2 = MissionObject("vehicle", "Vehicle")
    v2.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0),
                                                    object_id="vehicle"))
    v2.add_tf("tip_frame", RelativePosition("ghost_frame", "tip_frame", (0.5, 0.0, 0.0)))
    bad.add_object(v2)
    with pytest.raises(RuleViolationError) as exc:
        bad.generate(tmp_path / "bad.bag")
    assert "unknown TF parent" in str(exc.value)


def test_add_tf_input_validation():
    o = MissionObject("vehicle", "Vehicle")
    with pytest.raises(ValueError):
        o.add_tf("", RelativePosition("vehicle", "x", (0.0, 0.0, 0.0)))
    with pytest.raises(ValueError):
        o.add_tf("a/b", RelativePosition("vehicle", "x", (0.0, 0.0, 0.0)))
    with pytest.raises(ValueError):
        o.add_tf("123", RelativePosition("vehicle", "x", (0.0, 0.0, 0.0)))
    with pytest.raises(ValueError):
        o.add_tf("ok", [])
    with pytest.raises(ValueError):
        o.add_tf("ok", [(0.0, "not-a-position")])
