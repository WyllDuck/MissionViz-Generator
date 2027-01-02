"""MissionViz generation rules — policed by the orchestrator before writing.

Each Rule is a class (inherit from `Rule` to add your own); `check()` returns
the violations it finds. The orchestrator runs every rule and fails fast with
one report listing all violations — user errors are never corrected silently,
and nothing is written when a rule fails.

The rules encode the recording format agreed for schema 3.0-bag:
- data topics live under their OWN structure, never under the reserved /mviz/
  namespace — except the system-generated position topics under
  /mviz/tf/<id> (ReservedNamespaceRule)
- object positions are only the two missionviz messages (EphemerisSample /
  RelativeState), stored in generated /mviz/tf/<id> topics linked by
  address; abstract objects have no position and no geometry, real objects
  need one (PositionRule, GeometryRule)
- the object tree (MissionObject.parent) is distinct from the position/TF
  tree (RelativePosition reference_id/target_id); parents must exist and be
  acyclic (ObjectTreeRule, PositionRule)
- topic membership goes through the per-object connections on
  /mviz/objects/<id>/topics: a TIME SERIES of full lists — every subscription
  change must be recorded at its timestamp, lists must reference declared
  topics, records must be time-ordered, and re-recording an identical list
  is redundant; a topic may connect to several objects (ConnectionRule,
  LifecycleRule)
- state is active/deactivated (StateRule); everything stays inside the
  recording's time bounds and series are time-ordered (LifecycleRule)
- event shape/color are defined in the message and must be consistent
  per kind group (EventStyleRule)
- topic dark periods mark real gaps between consecutive messages; boundaries
  must be sample times and no sample may fall inside (DarkRule)
"""

import re
from abc import ABC, abstractmethod
from dataclasses import dataclass

from missionviz_msgs.bagio import MARKER_TYPES, TF_PREFIX, normalize_path
from missionviz_msgs.types import epoch_to_ns

from .model import (Recording, Position, EphemerisPosition, RelativePosition,
                    Geometry, PrimitiveGeometry, MeshGeometry, State)


@dataclass
class Violation:
    """One rule violation found in the user's data."""
    rule: str
    message: str

    def __str__(self):
        return f"[{self.rule}] {self.message}"


class Rule(ABC):
    """Base class for generation rules — inherit and implement check()."""

    name = "rule"

    @abstractmethod
    def check(self, rec: Recording) -> list[Violation]:
        """Return every violation of this rule found in `rec`."""
        raise NotImplementedError


def _violation(rule: Rule, message: str) -> Violation:
    return Violation(rule.name, message)


class ReservedNamespaceRule(Rule):
    """Data topics never use the reserved /mviz/ namespace; object ids are
    safe path segments (they appear in reserved topic paths)."""

    name = "reserved-namespace"
    RESERVED = "/mviz"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        for t in rec.topics:
            p = normalize_path(t.path)
            if getattr(t, "generated", False):
                continue  # system-generated position topic (/mviz/tf/<id>)
            if p == self.RESERVED or p.startswith(self.RESERVED + "/"):
                out.append(_violation(self, f"data topic {p!r} uses the reserved /mviz/ "
                                            f"namespace — data topics must live under their own structure"))
        for o in rec.objects:
            if not o.id or "/" in o.id:
                out.append(_violation(self, f"object id {o.id!r} must be non-empty and contain no '/' "
                                            f"(it is used in reserved topic paths)"))
        return out


class PositionRule(Rule):
    """Positions are only the two missionviz messages (stored in the generated
    /mviz/tf/<id> topics); abstract objects have none; relative edges
    reference existing objects or sub-TF frames (the TF tree)."""

    name = "position"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        ids = {o.id for o in rec.objects}
        subtf_names = {spec["name"] for o in rec.objects for spec in o.sub_tfs}
        frames = ids | subtf_names
        for o in rec.objects:
            if not o.snapshots:
                out.append(_violation(self, f"object {o.id!r} has no snapshots — objects are a "
                                             f"time series on /mviz/objects"))
            for t, pos in o.position_samples:
                if not isinstance(pos, Position):
                    out.append(_violation(self, f"object {o.id!r} @ t={t}: position must be a "
                                                f"Position (EphemerisPosition/RelativePosition)"))
                    continue
                if isinstance(pos, RelativePosition):
                    if not pos.reference_id or not pos.target_id:
                        out.append(_violation(self, f"object {o.id!r} @ t={t}: relative position "
                                                    f"needs reference_id and target_id"))
                    else:
                        if pos.reference_id not in ids:
                            out.append(_violation(self, f"object {o.id!r} @ t={t}: reference_id "
                                                        f"{pos.reference_id!r} is not an object in this "
                                                        f"recording (unknown TF parent)"))
                        if pos.target_id != o.id:
                            out.append(_violation(self, f"object {o.id!r} @ t={t}: target_id "
                                                        f"{pos.target_id!r} must be the object itself"))
            for spec in o.sub_tfs:
                for t, pos in spec["samples"]:
                    if not isinstance(pos, Position):
                        out.append(_violation(self, f"sub-TF {spec['name']!r} @ t={t}: sample must be "
                                                    f"a Position (EphemerisPosition/RelativePosition)"))
                        continue
                    if isinstance(pos, RelativePosition):
                        if not pos.reference_id or not pos.target_id:
                            out.append(_violation(self, f"sub-TF {spec['name']!r} @ t={t}: relative "
                                                        f"position needs reference_id and target_id"))
                        else:
                            if pos.reference_id not in frames:
                                out.append(_violation(self, f"sub-TF {spec['name']!r} @ t={t}: "
                                                            f"reference_id {pos.reference_id!r} is not an "
                                                            f"object or sub-TF frame (unknown TF parent)"))
                            if pos.target_id != spec["name"]:
                                out.append(_violation(self, f"sub-TF {spec['name']!r} @ t={t}: target_id "
                                                            f"{pos.target_id!r} must be the sub-TF itself"))
        for ev in rec.events:
            if ev.position is not None and not isinstance(ev.position, Position):
                out.append(_violation(self, f"event {ev.name!r} @ t={ev.t}: position must be a "
                                            f"Position instance"))
        return out


class ObjectTreeRule(Rule):
    """The object tree (parent) must reference existing objects, never itself,
    and never cycle — it is distinct from the position/TF tree."""

    name = "object-tree"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        ids = {o.id for o in rec.objects}
        parent_of = {o.id: (o.parent or "") for o in rec.objects}
        for o in rec.objects:
            parent = parent_of[o.id]
            if parent and parent not in ids:
                out.append(_violation(self, f"object {o.id!r} has unknown parent {parent!r}"))
            if parent == o.id:
                out.append(_violation(self, f"object {o.id!r} is its own parent"))
        for oid in ids:
            seen = set()
            cur = oid
            while parent_of.get(cur):
                cur = parent_of[cur]
                if cur in seen or cur == oid:
                    out.append(_violation(self, f"object tree cycle involving {oid!r}"))
                    break
                seen.add(cur)
        return out


class ConnectionRule(Rule):
    """Topic connections must reference declared data topics (a topic may
    connect to several objects), and only actual changes may be recorded:
    each TopicList is a full list, so re-recording an identical list is
    redundant."""

    name = "connections"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        declared = {normalize_path(t.path) for t in rec.topics}
        for o in rec.objects:
            # generated TF topics (main TFs + sub-TFs) are declared in /mviz/meta
            # by the module — connections may reference them
            for gd in o.generated_tf_topics(rec.duration_s):
                declared.add(normalize_path(gd["path"]))
        for o in rec.objects:
            for t, paths in o.connections:
                for p in paths:
                    if normalize_path(p) not in declared:
                        out.append(_violation(self, f"object {o.id!r} @ t={t} connects to undeclared "
                                                    f"topic {p!r}"))
            for (t0, p0), (t1, p1) in zip(o.connections, o.connections[1:]):
                if p0 == p1:
                    out.append(_violation(self, f"object {o.id!r} re-records an identical topic list "
                                                f"at t={t1} (previous at t={t0}) — record only changes"))
        return out


class TFRule(Rule):
    """Sub-TF frames (added with `add_tf`) live in the global /mviz/tf/<name>
    namespace: names must be valid path segments, must not collide with an
    object id (an object's main TF lives at /mviz/tf/<id>) and must be unique
    across the whole recording; sample times must be ordered and in bounds."""

    name = "tf"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        ids = {o.id for o in rec.objects}
        seen: dict[str, str] = {}
        dur = float(rec.duration_s)
        for o in rec.objects:
            for spec in o.sub_tfs:
                name = spec["name"]
                where = f"object {o.id!r} sub-TF {name!r}"
                if not isinstance(name, str) or not name or "/" in name or name.isdigit():
                    out.append(_violation(self, f"{where}: name must be a non-empty path segment "
                                                f"(no '/', not all digits)"))
                    continue
                if name in ids:
                    out.append(_violation(self, f"{where}: name collides with object id {name!r} "
                                                f"(its main TF lives at /mviz/tf/{name})"))
                if name in seen:
                    out.append(_violation(self, f"{where}: duplicate sub-TF name — already declared "
                                                f"on object {seen[name]!r} (the /mviz/tf/ namespace "
                                                f"is global)"))
                else:
                    seen[name] = o.id
                samples = spec["samples"]
                if not samples:
                    out.append(_violation(self, f"{where}: needs at least one position sample"))
                    continue
                prev = None
                for t, _pos in samples:
                    if prev is not None and t < prev:
                        out.append(_violation(self, f"{where} @ t={t}: sample times must be "
                                                    f"non-decreasing"))
                        break
                    prev = t
                for t, _pos in samples:
                    if not (0.0 <= t <= dur):
                        out.append(_violation(self, f"{where} @ t={t}: sample time outside the "
                                                    f"recording [0, {dur}]"))
                        break
                t0, t1 = spec.get("t_start"), spec.get("t_end")
                if t0 is not None and not (0.0 <= t0 <= dur):
                    out.append(_violation(self, f"{where}: t_start={t0} outside [0, {dur}]"))
                if t1 is not None and not (0.0 <= t1 <= dur):
                    out.append(_violation(self, f"{where}: t_end={t1} outside [0, {dur}]"))
                if t0 is not None and t1 is not None and t0 > t1:
                    out.append(_violation(self, f"{where}: t_start={t0} after t_end={t1}"))
        return out


class GeometryRule(Rule):
    """Geometry is an RViz-style marker: a supported primitive or a mesh file
    address; abstract objects (no position) carry no geometry."""

    name = "geometry"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        for o in rec.objects:
            abstract = not o.position_samples
            for s in o.snapshots:
                g = s.geometry
                if g is None:
                    continue
                if abstract:
                    out.append(_violation(self, f"abstract object {o.id!r} @ t={s.t} must not carry "
                                                f"geometry (no position on the map)"))
                if not isinstance(g, Geometry):
                    out.append(_violation(self, f"object {o.id!r} @ t={s.t}: geometry must be a "
                                                f"Geometry (PrimitiveGeometry/MeshGeometry)"))
                    continue
                if isinstance(g, MeshGeometry):
                    if not g.mesh_resource:
                        out.append(_violation(self, f"object {o.id!r} @ t={s.t}: mesh geometry needs "
                                                    f"a mesh_resource file address"))
                elif isinstance(g, PrimitiveGeometry):
                    if g.marker_type not in MARKER_TYPES:
                        out.append(_violation(self, f"object {o.id!r} @ t={s.t}: unknown marker type "
                                                    f"{g.marker_type!r} (one of {sorted(MARKER_TYPES)})"))
                if len(g.scale) != 3 or any(v <= 0 for v in g.scale):
                    out.append(_violation(self, f"object {o.id!r} @ t={s.t}: scale must be 3 positive "
                                                f"numbers (metres)"))
                if len(g.color) not in (3, 4) or any(not 0.0 <= v <= 1.0 for v in g.color):
                    out.append(_violation(self, f"object {o.id!r} @ t={s.t}: color must be 3-4 "
                                                f"components in [0, 1] (RGBA)"))
        return out


class StateRule(Rule):
    """Snapshot state is active (0), deactivated (1) or idle (2) — nothing else."""

    name = "state"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        for o in rec.objects:
            for s in o.snapshots:
                if int(s.state) not in (int(State.ACTIVE), int(State.DEACTIVATED),
                                        int(State.IDLE)):
                    out.append(_violation(self, f"object {o.id!r} @ t={s.t}: invalid state "
                                                f"{s.state!r} (ACTIVE=0 / DEACTIVATED=1 / IDLE=2)"))
        return out


class LifecycleRule(Rule):
    """Everything stays inside the recording's time bounds; series are
    time-ordered; the epoch is valid ISO-8601 UTC."""

    name = "lifecycle"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        dur = rec.duration_s
        try:
            epoch_to_ns(rec.epoch)
        except Exception:
            out.append(_violation(self, f"epoch {rec.epoch!r} is not valid ISO-8601 UTC"))
        if dur <= 0:
            out.append(_violation(self, f"duration_s must be positive, got {dur}"))

        def in_bounds(t, what):
            if not 0.0 <= float(t) <= dur:
                out.append(_violation(self, f"{what} @ t={t} is outside [0, {dur}] s"))

        for ev in rec.events:
            in_bounds(ev.t, f"event {ev.name!r}")
        for seg in rec.segments:
            if not 0.0 <= seg.t_start <= seg.t_end <= dur:
                out.append(_violation(self, f"segment {seg.name!r} bounds [{seg.t_start}, {seg.t_end}] "
                                            f"must satisfy 0 <= t_start <= t_end <= {dur}"))
        for t in rec.topics:
            if not 0.0 <= t.t_start <= t.t_end <= dur:
                out.append(_violation(self, f"topic {t.path!r} bounds [{t.t_start}, {t.t_end}] must "
                                            f"satisfy 0 <= t_start <= t_end <= {dur}"))
            ts = list(t.series["t"])
            if not ts:
                out.append(_violation(self, f"topic {t.path!r} has an empty series"))
                continue
            if any(b < a for a, b in zip(ts, ts[1:])):
                out.append(_violation(self, f"topic {t.path!r} series times must be non-decreasing"))
            in_bounds(ts[0], f"topic {t.path!r} first sample")
            in_bounds(ts[-1], f"topic {t.path!r} last sample")
        for o in rec.objects:
            for s in o.snapshots:
                in_bounds(s.t, f"object {o.id!r} snapshot")
            pts = [t for t, _ in o.position_samples]
            for t in pts:
                in_bounds(t, f"object {o.id!r} position sample")
            if any(b < a for a, b in zip(pts, pts[1:])):
                out.append(_violation(self, f"object {o.id!r} position sample times must be "
                                            f"non-decreasing"))
            for t, _ in o.connections:
                in_bounds(t, f"object {o.id!r} connection")
            cts = [t for t, _ in o.connections]
            if any(b < a for a, b in zip(cts, cts[1:])):
                out.append(_violation(self, f"object {o.id!r} connection times must be non-decreasing"))
        return out


# Event marker shapes known to the app (frontend/js/state.js SHAPES).
EVENT_SHAPES = ("circle", "square", "triangle", "diamond", "star", "cross",
                "pentagon", "hexagon")

_HEX_COLOR = re.compile(r"^#[0-9a-fA-F]{6}([0-9a-fA-F]{2})?$")


class EventStyleRule(Rule):
    """Event styling is defined in the message (Event.shape / Event.color)
    and must be consistent per kind group: the app styles events per kind
    (timeline sublevel), so all events of the same kind must share the same
    non-empty shape and the same non-empty color. Empty values mean "not
    specified" (the app default applies) and may be mixed with specified
    ones. Shape names must be known to the app; colors must be CSS hex
    ("#rrggbb" or "#rrggbbaa")."""

    name = "event-style"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        groups: dict[str, list] = {}
        for ev in rec.events:
            groups.setdefault(ev.kind or "", []).append(ev)
        for kind, evs in groups.items():
            label = kind or "(no kind)"
            shapes = {ev.shape for ev in evs if ev.shape}
            colors = {ev.color for ev in evs if ev.color}
            if len(shapes) > 1:
                out.append(_violation(
                    self, f"event kind {label!r} has conflicting shapes "
                          f"{sorted(shapes)} — all events of a kind group must "
                          f"share the same shape"))
            if len(colors) > 1:
                out.append(_violation(
                    self, f"event kind {label!r} has conflicting colors "
                          f"{sorted(colors)} — all events of a kind group must "
                          f"share the same color"))
            for ev in evs:
                if ev.shape and ev.shape not in EVENT_SHAPES:
                    out.append(_violation(
                        self, f"event {ev.name!r} @ t={ev.t}: unknown shape "
                              f"{ev.shape!r} (one of {list(EVENT_SHAPES)})"))
                if ev.color and not _HEX_COLOR.match(ev.color):
                    out.append(_violation(
                        self, f"event {ev.name!r} @ t={ev.t}: invalid color "
                              f"{ev.color!r} (expected '#rrggbb' or '#rrggbbaa')"))
        return out


class DarkRule(Rule):
    """Topic dark periods (TopicInfo.dark / DataTopic.dark): a list of
    (t1, t2) intervals during which the topic sends NO message. Strict
    semantics: each boundary must be an actual sample time of the topic and
    no sample may fall strictly between the two boundaries — a dark
    interval marks a real gap between two consecutive messages, so readers
    must not interpolate or hold values across it. Intervals must be well
    defined (t1 < t2, inside the recording bounds), time-ordered and
    non-overlapping. Structure (pairs of finite numbers) is validated by
    DataTopic at construction time. Dark is TOPIC-level silence —
    distinct from an object's idle state (Object.msg), which keeps the
    object alive but draws nothing on the map."""

    name = "dark"
    EPS = 1e-9

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        dur = rec.duration_s
        for topic in rec.topics:
            dark = getattr(topic, "dark", None) or []
            if not dark:
                continue
            samples = [float(t) for t in topic.series["t"]]
            prev_t2 = None
            for idx, (t1, t2) in enumerate(dark):
                where = f"topic {topic.path!r} dark interval #{idx + 1} ({t1}, {t2})"
                if not t1 < t2:
                    out.append(_violation(
                        self, f"{where}: ill-defined interval — need t1 < t2"))
                    continue
                if not (0.0 <= t1 <= dur and 0.0 <= t2 <= dur):
                    out.append(_violation(
                        self, f"{where}: outside the recording bounds [0, {dur}] s"))
                if prev_t2 is not None and t1 < prev_t2 - self.EPS:
                    out.append(_violation(
                        self, f"{where}: dark intervals must be time-ordered and "
                              f"non-overlapping (previous interval ends at t={prev_t2})"))
                prev_t2 = t2
                for boundary in (t1, t2):
                    if not any(abs(boundary - s) <= self.EPS for s in samples):
                        out.append(_violation(
                            self, f"{where}: boundary t={boundary} is not a sample time "
                                  f"of the topic — dark boundaries need a topic message "
                                  f"defined to be valid"))
                for s in samples:
                    if t1 + self.EPS < s < t2 - self.EPS:
                        out.append(_violation(
                            self, f"{where}: sample at t={s} falls inside the dark "
                                  f"period — a topic cannot send messages while dark"))
                        break
        return out
