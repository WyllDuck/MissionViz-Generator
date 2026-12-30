"""Tests for event shape/color in the message and the EventStyleRule
(group-consistency validation)."""

import pytest

from missionviz import (Recording, MissionObject, Event, EphemerisPosition,
                        EventStyleRule, RuleViolationError)
from missionviz.reader import BagReader, read_bag

EPOCH = "2026-03-01T14:00:00Z"


def _rec(events):
    """A minimal valid recording (one grounded object) with the given events."""
    rec = Recording("style", EPOCH, 600.0)
    ground = MissionObject("ground", "Ground")
    ground.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0), object_id="ground"))
    rec.add_object(ground)
    for ev in events:
        rec.add_event(ev)
    return rec


def test_shape_color_round_trip(tmp_path):
    rec = _rec([
        Event(0.0, "liftoff", "milestone", shape="circle", color="#ff9500"),
        Event(150.0, "staging", "milestone", shape="circle", color="#ff9500"),
        Event(520.0, "SECO", "derived", shape="square", color="#ff3b30"),
    ])
    out = tmp_path / "style.bag"
    rec.generate(out)

    bag = BagReader(str(out))
    cat = bag.catalog
    assert cat["parse_errors"] == []
    evs = {e["name"]: e for e in cat["events"]}
    assert evs["liftoff"]["shape"] == "circle"
    assert evs["liftoff"]["color"] == "#ff9500"
    assert evs["SECO"]["shape"] == "square"
    assert evs["SECO"]["color"] == "#ff3b30"
    bag.close()

    # dict-level round trip preserves the styling
    d = read_bag(str(out))
    assert d["events"][0]["shape"] == "circle"
    rec2 = Recording.from_dict(d)
    out2 = tmp_path / "style2.bag"
    rec2.generate(out2)
    assert out.read_bytes() == out2.read_bytes()


def test_events_without_style_omit_the_fields(tmp_path):
    rec = _rec([Event(0.0, "liftoff", "milestone")])
    out = tmp_path / "plain.bag"
    rec.generate(out)
    bag = BagReader(str(out))
    ev = bag.catalog["events"][0]
    assert "shape" not in ev and "color" not in ev
    bag.close()


def test_conflicting_shapes_in_a_kind_group_fail(tmp_path):
    rec = _rec([
        Event(0.0, "a", "milestone", shape="circle"),
        Event(10.0, "b", "milestone", shape="square"),
    ])
    with pytest.raises(RuleViolationError, match="conflicting shapes"):
        rec.generate(tmp_path / "bad.bag")


def test_conflicting_colors_in_a_kind_group_fail(tmp_path):
    rec = _rec([
        Event(0.0, "a", "milestone", color="#ff9500"),
        Event(10.0, "b", "milestone", color="#ff3b30"),
    ])
    with pytest.raises(RuleViolationError, match="conflicting colors"):
        rec.generate(tmp_path / "bad.bag")


def test_different_kinds_may_differ_and_empty_is_allowed(tmp_path):
    # different groups may use different styles; empty (unspecified) may mix
    # with specified values inside a group; 6- and 8-digit hex are both valid
    rec = _rec([
        Event(0.0, "a", "milestone", shape="circle", color="#ff9500"),
        Event(10.0, "b", "milestone"),                                # unspecified
        Event(20.0, "c", "derived", shape="square", color="#ff3b30aa"),
        Event(30.0, "d", "derived", shape="square", color="#ff3b30aa"),
    ])
    rec.generate(tmp_path / "ok.bag")   # must not raise


def test_unknown_shape_and_bad_color_fail(tmp_path):
    rec = _rec([Event(0.0, "a", "milestone", shape="blob")])
    with pytest.raises(RuleViolationError, match="unknown shape"):
        rec.generate(tmp_path / "bad1.bag")

    rec = _rec([Event(0.0, "a", "milestone", color="red")])
    with pytest.raises(RuleViolationError, match="invalid color"):
        rec.generate(tmp_path / "bad2.bag")

    rec = _rec([Event(0.0, "a", "milestone", color="#ff950")])
    with pytest.raises(RuleViolationError, match="invalid color"):
        rec.generate(tmp_path / "bad3.bag")


def test_rule_check_reports_violations_directly():
    rec = _rec([
        Event(0.0, "a", "milestone", shape="circle", color="#ff9500"),
        Event(10.0, "b", "milestone", shape="star", color="#00ff00"),
    ])
    violations = EventStyleRule().check(rec)
    names = {v.rule for v in violations}
    assert names == {"event-style"}
    messages = " | ".join(v.message for v in violations)
    assert "conflicting shapes" in messages
    assert "conflicting colors" in messages
