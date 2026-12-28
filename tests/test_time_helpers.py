"""Tests for t_from_absolute / Recording.add_event_at — placing events by
absolute time instead of counting seconds from the recording epoch."""

from datetime import datetime, timezone, timedelta

import pytest

from missionviz import (Recording, Event, MissionObject, EphemerisPosition,
                        t_from_absolute)
from missionviz.reader import BagReader

EPOCH = "2026-03-01T14:00:00Z"


def _with_ground(rec):
    """The format guard requires /mviz/objects — give the recording one object."""
    ground = MissionObject("ground", "Ground")
    ground.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0), object_id="ground"))
    rec.add_object(ground)
    return rec


def test_t_from_absolute_iso_strings():
    assert t_from_absolute("2026-03-01T14:05:30Z", EPOCH) == pytest.approx(330.0)
    assert t_from_absolute("2026-03-01T14:00:00Z", EPOCH) == pytest.approx(0.0)
    # fractional seconds
    assert t_from_absolute("2026-03-01T14:00:00.500Z", EPOCH) == pytest.approx(0.5)
    # UTC offsets are honored
    assert t_from_absolute("2026-03-01T16:00:00+02:00", EPOCH) == pytest.approx(0.0)
    assert t_from_absolute("2026-03-01T09:00:00-05:00", EPOCH) == pytest.approx(0.0)
    # before the epoch -> negative t
    assert t_from_absolute("2026-03-01T13:59:00Z", EPOCH) == pytest.approx(-60.0)
    # a different epoch shifts the result
    assert t_from_absolute("2026-03-01T14:05:00Z", "2026-03-01T12:00:00Z") == pytest.approx(7500.0)


def test_t_from_absolute_datetimes():
    aware = datetime(2026, 3, 1, 14, 5, 0, tzinfo=timezone.utc)
    assert t_from_absolute(aware, EPOCH) == pytest.approx(300.0)
    # naive datetimes are read as UTC
    naive = datetime(2026, 3, 1, 14, 5, 0)
    assert t_from_absolute(naive, EPOCH) == pytest.approx(300.0)
    # datetime epoch works too
    assert t_from_absolute(aware, datetime(2026, 3, 1, 14, 0, 0, tzinfo=timezone.utc)) == pytest.approx(300.0)
    # non-UTC aware datetime
    plus2 = datetime(2026, 3, 1, 16, 5, 0, tzinfo=timezone(timedelta(hours=2)))
    assert t_from_absolute(plus2, EPOCH) == pytest.approx(300.0)


def test_add_event_at_computes_t_and_writes_the_message(tmp_path):
    rec = _with_ground(Recording("abs", EPOCH, 600.0))
    ev = rec.add_event_at("2026-03-01T14:05:00Z", "max-q", "derived")
    assert isinstance(ev, Event)
    assert ev.t == pytest.approx(300.0)
    # same message as the explicit-t form
    rec2 = _with_ground(Recording("abs", EPOCH, 600.0))
    rec2.add_event(Event(300.0, "max-q", "derived"))
    assert rec.events[0].to_dict() == rec2.events[0].to_dict()

    out = tmp_path / "abs.bag"
    rec.generate(out)
    bag = BagReader(str(out))
    cat = bag.catalog
    assert cat["parse_errors"] == []
    assert len(cat["events"]) == 1
    assert cat["events"][0]["t"] == pytest.approx(300.0)
    assert cat["events"][0]["name"] == "max-q"
    bag.close()


def test_add_event_at_with_datetime_and_position(tmp_path):
    from missionviz import EphemerisPosition

    rec = _with_ground(Recording("abs2", EPOCH, 600.0))
    rec.add_event_at(datetime(2026, 3, 1, 14, 2, 30, tzinfo=timezone.utc),
                     "liftoff", "milestone",
                     position=EphemerisPosition((6.5e6, 0.0, 0.0), object_id="vehicle"))
    out = tmp_path / "abs2.bag"
    rec.generate(out)
    bag = BagReader(str(out))
    cat = bag.catalog
    assert cat["parse_errors"] == []
    ev = cat["events"][0]
    assert ev["t"] == pytest.approx(150.0)
    assert ev["position"]["type"] == "ephemeris"
    bag.close()


def test_add_event_at_out_of_bounds_fails_loudly(tmp_path):
    from missionviz import RuleViolationError

    rec = Recording("abs3", EPOCH, 60.0)
    rec.add_event_at("2026-03-01T14:05:00Z", "too-late", "milestone")  # t=300 > 60 s
    with pytest.raises(RuleViolationError):
        rec.generate(tmp_path / "abs3.bag")
