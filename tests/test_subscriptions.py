"""Time-varying object-topic subscriptions (/mviz/objects/<id>/topics).

The format stores a TIME SERIES of full TopicList messages per object:
every subscription change during the recording must be recorded at its
timestamp, and the active list at time t is the latest record at or
before t (empty before the first record).
"""

import pytest

from missionviz.model import Recording, MissionObject, DataTopic
from missionviz.orchestrator import MissionVizOrchestrator, RuleViolationError
from missionviz_msgs.types import get_typestore


def scalar(path):
    return DataTopic(path, "scalar", {"t": [0.0, 100.0], "v": [1.0, 2.0]})


def make_rec(*objects):
    rec = Recording(name="t", epoch="2025-01-01T00:00:00Z", duration_s=100.0)
    rec.add_topic(scalar("/a/b"))
    rec.add_topic(scalar("/c/d"))
    for o in objects:
        rec.add_object(o)
    return rec


def abstract_obj(oid):
    o = MissionObject(oid)
    o.add_snapshot(0.0)  # abstract: no position, no geometry
    return o


# --- model API -------------------------------------------------------------

def test_set_topics_records_full_lists():
    o = abstract_obj("obj")
    o.set_topics(0.0, "/a/b")
    o.set_topics(10.0, "/a/b", "/c/d")
    o.set_topics(20.0, "/c/d")
    assert o.to_dict()["connections"] == {
        "t": [0.0, 10.0, 20.0],
        "topics": [["/a/b"], ["/a/b", "/c/d"], ["/c/d"]],
    }


def test_topics_at_returns_latest_record_at_or_before_t():
    o = abstract_obj("obj")
    o.set_topics(10.0, "/a/b")
    o.set_topics(20.0, "/c/d")
    assert o.topics_at(0.0) == []          # before the first record
    assert o.topics_at(10.0) == ["/a/b"]   # at the record
    assert o.topics_at(15.0) == ["/a/b"]   # between records
    assert o.topics_at(99.0) == ["/c/d"]   # after the last record


def test_connect_accumulates_and_disconnect_removes():
    o = abstract_obj("obj")
    o.connect(0.0, "/a/b")
    o.connect(10.0, "/c/d")
    assert o.topics_at(50.0) == ["/a/b", "/c/d"]
    o.disconnect(20.0, "/a/b")
    assert o.topics_at(50.0) == ["/c/d"]
    assert o.topics_at(15.0) == ["/a/b", "/c/d"]
    o.disconnect(30.0, "/c/d")
    assert o.topics_at(50.0) == []         # empty list = no subscriptions


def test_connect_deduplicates_and_normalizes():
    o = abstract_obj("obj")
    o.connect(0.0, "a/b", "/a/b")
    assert o.topics_at(0.0) == ["/a/b"]


# --- rules -------------------------------------------------------------------

def test_out_of_order_connection_times_are_rejected():
    o = abstract_obj("obj")
    o.set_topics(50.0, "/a/b")
    o.set_topics(10.0, "/c/d")
    violations = MissionVizOrchestrator().validate(make_rec(o))
    assert any("non-decreasing" in str(v) for v in violations)


def test_identical_consecutive_lists_are_rejected():
    o = abstract_obj("obj")
    o.set_topics(0.0, "/a/b")
    o.set_topics(10.0, "/a/b")
    violations = MissionVizOrchestrator().validate(make_rec(o))
    assert any("identical topic list" in str(v) for v in violations)


def test_undeclared_connected_topic_is_rejected():
    o = abstract_obj("obj")
    o.set_topics(0.0, "/nope")
    violations = MissionVizOrchestrator().validate(make_rec(o))
    assert any("undeclared" in str(v) for v in violations)


def test_generate_writes_nothing_on_violation(tmp_path):
    o = abstract_obj("obj")
    o.set_topics(50.0, "/a/b")
    o.set_topics(10.0, "/c/d")
    out = tmp_path / "bad.bag"
    with pytest.raises(RuleViolationError):
        MissionVizOrchestrator().generate(make_rec(o), out)
    assert not out.exists()


# --- roundtrip through the translator ----------------------------------------

def test_subscription_history_roundtrips_through_the_bag(tmp_path):
    from rosbags.highlevel import AnyReader

    o = abstract_obj("obj")
    o.connect(0.0, "/a/b")
    o.connect(10.0, "/c/d")
    o.disconnect(20.0, "/a/b")
    out = tmp_path / "sub.bag"
    MissionVizOrchestrator().generate(make_rec(o), out)

    ts = get_typestore()
    found = []
    with AnyReader([out]) as reader:
        for conn in reader.connections:
            if conn.topic == "/mviz/objects/obj/topics":
                for conn2, timestamp, raw in reader.messages(connections=[conn]):
                    msg = reader.deserialize(raw, conn2.msgtype)
                    found.append((timestamp, list(msg.topics)))
    assert [t for t, _ in found] == sorted(t for t, _ in found)
    assert [topics for _, topics in found] == [
        ["/a/b"], ["/a/b", "/c/d"], ["/c/d"],
    ]
