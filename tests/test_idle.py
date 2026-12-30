"""Tests for topic idle periods (TopicInfo.idle / DataTopic.idle).

Idle periods are (t1, t2) intervals during which a topic sends NO message.
Strict semantics (IdleRule): each boundary must be an actual sample time of
the topic, no sample may fall strictly between the boundaries (the interval
marks a real gap between two consecutive messages), intervals must be
well defined (t1 < t2), inside the recording bounds, time-ordered and
non-overlapping. Structure (pairs of finite numbers) is validated by
DataTopic at construction time.
"""

import pytest

from missionviz import (Recording, MissionObject, DataTopic, IdleRule,
                        RuleViolationError)
from missionviz.reader import BagReader, read_bag

EPOCH = "2026-03-01T14:00:00Z"


def _rec(topic):
    """A minimal valid recording (one abstract object) carrying `topic`."""
    rec = Recording("idle", EPOCH, 600.0)
    obj = MissionObject("veh")
    obj.add_snapshot(0.0)  # abstract: no position
    rec.add_object(obj)
    rec.add_topic(topic)
    obj.set_topics(0.0, topic.path)
    return rec


def _scalar(idle=None, t=(0.0, 100.0, 200.0, 600.0)):
    return DataTopic("/telecom/link", "scalar",
                     {"t": list(t), "v": [float(i) for i in range(len(t))]},
                     idle=idle)


# --- round trip -------------------------------------------------------------

def test_idle_round_trip(tmp_path):
    rec = _rec(_scalar(idle=[(100.0, 200.0)]))
    out = tmp_path / "idle.bag"
    rec.generate(out)

    bag = BagReader(str(out))
    assert bag.catalog["parse_errors"] == []
    tp = [t for t in bag.catalog["topics"] if t["path"] == "/telecom/link"][0]
    assert tp["idle"] == [[100.0, 200.0]]
    bag.close()

    # dict-level round trip + byte-identical re-generation
    d = read_bag(str(out))
    tp = [t for t in d["topics"] if t["path"] == "/telecom/link"][0]
    assert tp["idle"] == [[100.0, 200.0]]
    assert tp["series"]["t"] == [0.0, 100.0, 200.0, 600.0]
    rec2 = Recording.from_dict(d)
    out2 = tmp_path / "idle2.bag"
    rec2.generate(out2)
    assert out.read_bytes() == out2.read_bytes()


def test_multiple_idle_intervals(tmp_path):
    rec = _rec(_scalar(idle=[(100.0, 200.0), (200.0, 600.0)],
                       t=(0.0, 100.0, 200.0, 600.0)))
    # note: (200, 600) shares the boundary sample at 200 with (100, 200)
    out = tmp_path / "multi.bag"
    rec.generate(out)
    d = read_bag(str(out))
    tp = [t for t in d["topics"] if t["path"] == "/telecom/link"][0]
    assert tp["idle"] == [[100.0, 200.0], [200.0, 600.0]]


def test_topic_without_idle_omits_the_field(tmp_path):
    rec = _rec(_scalar())
    out = tmp_path / "plain.bag"
    rec.generate(out)
    bag = BagReader(str(out))
    tp = [t for t in bag.catalog["topics"] if t["path"] == "/telecom/link"][0]
    assert "idle" not in tp
    bag.close()
    d = read_bag(str(out))
    tp = [t for t in d["topics"] if t["path"] == "/telecom/link"][0]
    assert "idle" not in tp


def test_model_to_dict():
    topic = _scalar(idle=[(100.0, 200.0)])
    d = topic.to_dict()
    assert d["idle"] == [[100.0, 200.0]]
    plain = _scalar().to_dict()
    assert "idle" not in plain


def test_recording_from_dict_preserves_idle():
    rec = _rec(_scalar(idle=[(100.0, 200.0)]))
    back = Recording.from_dict(rec.to_dict())
    topic = [t for t in back.topics if t.path == "/telecom/link"][0]
    assert topic.idle == [(100.0, 200.0)]


# --- structure validation (DataTopic construction) ---------------------------

def test_malformed_pair_rejected():
    with pytest.raises(ValueError, match="idle entries must be"):
        _scalar(idle=[(100.0,)])
    with pytest.raises(ValueError, match="idle entries must be"):
        _scalar(idle=[100.0])
    with pytest.raises(ValueError, match="idle entries must be"):
        _scalar(idle=[(100.0, 200.0, 300.0)])


def test_non_finite_rejected():
    with pytest.raises(ValueError, match="idle times must be finite"):
        _scalar(idle=[(float("nan"), 200.0)])
    with pytest.raises(ValueError, match="idle times must be finite"):
        _scalar(idle=[(100.0, float("inf"))])


# --- IdleRule semantics ------------------------------------------------------

def _violations(topic):
    return IdleRule().check(_rec(topic))


def test_boundary_not_a_sample_time():
    v = _violations(_scalar(idle=[(100.0, 250.0)]))
    assert any("not a sample time" in x.message and "250.0" in x.message for x in v)


def test_sample_inside_idle_period():
    # samples at 0, 100, 150, 200, 600; idle (100, 200) contains 150
    v = _violations(_scalar(idle=[(100.0, 200.0)], t=(0.0, 100.0, 150.0, 200.0, 600.0)))
    assert any("falls inside the idle" in x.message and "150.0" in x.message for x in v)


def test_ill_defined_interval():
    v = _violations(_scalar(idle=[(200.0, 100.0)]))
    assert any("ill-defined" in x.message for x in v)
    v = _violations(_scalar(idle=[(100.0, 100.0)]))
    assert any("ill-defined" in x.message for x in v)


def test_outside_recording_bounds():
    v = _violations(_scalar(idle=[(100.0, 700.0)]))
    assert any("outside the recording bounds" in x.message for x in v)
    v = _violations(_scalar(idle=[(-5.0, 100.0)]))
    assert any("outside the recording bounds" in x.message for x in v)


def test_overlapping_intervals():
    v = _violations(_scalar(idle=[(100.0, 200.0), (150.0, 600.0)],
                            t=(0.0, 100.0, 150.0, 200.0, 600.0)))
    assert any("non-overlapping" in x.message for x in v)


def test_unsorted_intervals():
    v = _violations(_scalar(idle=[(200.0, 600.0), (100.0, 200.0)]))
    assert any("time-ordered" in x.message for x in v)


def test_shared_boundary_allowed():
    # consecutive intervals may share a boundary sample time
    assert _violations(_scalar(idle=[(100.0, 200.0), (200.0, 600.0)])) == []


def test_valid_idle_passes_rule():
    assert _violations(_scalar(idle=[(100.0, 200.0)])) == []
    assert _violations(_scalar()) == []


def test_generate_refuses_invalid_idle(tmp_path):
    rec = _rec(_scalar(idle=[(100.0, 250.0)]))
    with pytest.raises(RuleViolationError):
        rec.generate(tmp_path / "bad.bag")
