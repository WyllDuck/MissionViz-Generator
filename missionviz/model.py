"""Data model for building MissionViz recordings (schema 3.0-bag).

Users define a recording with these classes, then call `Recording.generate()`:
the orchestrator polices the MissionViz rules and the translator writes the
.bag file. The class hierarchies mirror the format rules:

- `Position`   — object/event positions; only the two missionviz position
                 messages are possible (`EphemerisPosition`, `RelativePosition`),
                 plus `NoPosition` for abstract objects.
- `Geometry`   — RViz-style visualization_msgs/Marker geometry:
                 `PrimitiveGeometry` (cube/sphere/cylinder/...) or
                 `MeshGeometry` (MESH_RESOURCE file address).
- `Recordable` — base for timestamped entries (`Event`, `Snapshot`).

`to_dict()` on every class produces exactly the recording-dict shape the
translator's `write_bag()` consumes.
"""

from abc import ABC, abstractmethod
from datetime import datetime, timezone
from enum import IntEnum
import math

from missionviz_msgs.bagio import (STATE_ACTIVE, STATE_DEACTIVATED,
                                   POSITION_NONE, POSITION_EPHEMERIS, POSITION_RELATIVE,
                                   MARKER_TYPES, normalize_path)
from missionviz_msgs.types import epoch_to_ns


def t_from_absolute(absolute, epoch) -> float:
    """Seconds since `epoch` for an absolute time.

    `absolute` is an ISO-8601 string (e.g. "2026-03-01T14:05:00Z"; UTC
    offsets like "+02:00" are accepted) or a `datetime` (naive datetimes
    are read as UTC); `epoch` is the recording epoch in the same forms.
    The result is float seconds and may be negative or fractional —
    useful to place events (or any `t`) by absolute time instead of
    counting seconds from the recording start.
    """
    def _ns(value) -> int:
        if isinstance(value, datetime):
            if value.tzinfo is None:
                value = value.replace(tzinfo=timezone.utc)
            return int(value.timestamp() * 1e9)
        return epoch_to_ns(str(value))
    return (_ns(absolute) - _ns(epoch)) / 1e9


# ---------------------------------------------------------------------------
# Attitude helpers — quaternions are [w, x, y, z] everywhere in this module
# ---------------------------------------------------------------------------

def quaternion_multiply(a, b):
    """Hamilton product a ⊗ b of [w,x,y,z] quaternions (apply b, then a).

    Matches Cesium.Quaternion.multiply(a, b) — the composition the app's
    globe uses (e.g. ENU frame ⊗ body-in-ENU attitude).
    """
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def enu_to_ecef_quaternion(lat_deg, lon_deg):
    """[w,x,y,z] orientation of the local ENU frame with respect to ECEF at
    the geodetic position (lat_deg, lon_deg) — what
    Cesium.Transforms.headingPitchRollQuaternion(position, HPR(0,0,0))
    returns (verified numerically against Cesium).

    Use it to build an EphemerisSample.orientation (body frame relative to
    `frame`) from a body-in-ENU attitude, the convention of /attitude/<id>
    quaternion topics:
        q_ecef = quaternion_multiply(enu_to_ecef_quaternion(lat, lon), q_body_enu)
    """
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    sl, cl = math.sin(lat), math.cos(lat)
    so, co = math.sin(lon), math.cos(lon)
    # Rows of the ECEF->ENU rotation: East, North, Up unit vectors in ECEF.
    r = ((-so, co, 0.0), (-sl * co, -sl * so, cl), (cl * co, cl * so, sl))
    # Orientation of the ENU frame in ECEF = quaternion of the transpose.
    m = tuple(tuple(r[j][i] for j in range(3)) for i in range(3))
    t = m[0][0] + m[1][1] + m[2][2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2.0
        q = (0.25 * s, (m[2][1] - m[1][2]) / s,
             (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        q = ((m[2][1] - m[1][2]) / s, 0.25 * s,
             (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s)
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        q = ((m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s,
             0.25 * s, (m[1][2] + m[2][1]) / s)
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
        q = ((m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s,
             (m[1][2] + m[2][1]) / s, 0.25 * s)
    n = math.sqrt(sum(v * v for v in q))
    return tuple(v / n for v in q)


class State(IntEnum):
    """Object snapshot state (missionviz_msgs/Object.state)."""
    ACTIVE = STATE_ACTIVE            # 0
    DEACTIVATED = STATE_DEACTIVATED  # 1 — kills the object at that instant


class PositionKind(IntEnum):
    """Object/event position kind (missionviz_msgs/Object.position_kind)."""
    NONE = POSITION_NONE          # 0 — abstract object, no position
    EPHEMERIS = POSITION_EPHEMERIS  # 1 — absolute EphemerisSample
    RELATIVE = POSITION_RELATIVE    # 2 — RelativeState in a reference frame


# ---------------------------------------------------------------------------
# Position hierarchy — only the two missionviz position messages are possible
# ---------------------------------------------------------------------------

class Position(ABC):
    """Base class for object/event positions."""

    kind: PositionKind = PositionKind.NONE

    @abstractmethod
    def to_dict(self):
        """Wire shape consumed by the translator's field builders."""
        raise NotImplementedError


class NoPosition(Position):
    """Abstract object/event: no position at all (never drawn on the map)."""

    kind = PositionKind.NONE

    def to_dict(self):
        return None


class EphemerisPosition(Position):
    """Absolute Cartesian state (missionviz_msgs/EphemerisSample).

    `orientation` is the attitude of the object's body frame relative to
    `frame` (ECEF/ICRF/TEME — the same frame as the position vectors), as
    [w, x, y, z]; identity when not supplied. `angular_velocity` (rad/s) and
    `covariance` (row-major 6x6) mirror RelativeState's attitude fields.
    """

    kind = PositionKind.EPHEMERIS

    def __init__(self, position, velocity=(0.0, 0.0, 0.0), acceleration=(0.0, 0.0, 0.0),
                 orientation=(1.0, 0.0, 0.0, 0.0), angular_velocity=(0.0, 0.0, 0.0),
                 covariance=None, *, frame=1, time_system=0, center_body="EARTH",
                 frame_id="ecef", object_id="", propagator=""):
        self.position = tuple(float(v) for v in position)
        self.velocity = tuple(float(v) for v in velocity)
        self.acceleration = tuple(float(v) for v in acceleration)
        self.orientation = tuple(float(v) for v in orientation)  # [w, x, y, z]
        self.angular_velocity = tuple(float(v) for v in angular_velocity)
        self.covariance = tuple(float(v) for v in (covariance if covariance is not None
                                                   else [0.0] * 36))
        self.frame = int(frame)
        self.time_system = int(time_system)
        self.center_body = center_body
        self.frame_id = frame_id
        self.object_id = object_id
        self.propagator = propagator

    def to_dict(self):
        d = {"type": "ephemeris",
             "position": list(self.position),
             "velocity": list(self.velocity),
             "acceleration": list(self.acceleration),
             "orientation": list(self.orientation),
             "angular_velocity": list(self.angular_velocity),
             "covariance": list(self.covariance),
             "frame": self.frame, "time_system": self.time_system,
             "center_body": self.center_body, "frame_id": self.frame_id,
             "object_id": self.object_id}
        if self.propagator:
            d["propagator"] = self.propagator
        return d

    @classmethod
    def from_dict(cls, d):
        """Build from a recording-dict position (see to_dict / read_bag)."""
        return cls(d["position"],
                   velocity=d.get("velocity", (0.0, 0.0, 0.0)),
                   acceleration=d.get("acceleration", (0.0, 0.0, 0.0)),
                   orientation=d.get("orientation", (1.0, 0.0, 0.0, 0.0)),
                   angular_velocity=d.get("angular_velocity", (0.0, 0.0, 0.0)),
                   covariance=d.get("covariance"),
                   frame=d.get("frame", 1), time_system=d.get("time_system", 0),
                   center_body=d.get("center_body", "EARTH"),
                   frame_id=d.get("frame_id", "ecef"),
                   object_id=d.get("object_id", ""),
                   propagator=d.get("propagator", ""))


class RelativePosition(Position):
    """Position in another object's body frame (missionviz_msgs/RelativeState).

    `reference_id`/`target_id` form the position/TF tree — distinct from the
    object tree built by `MissionObject.parent`.
    """

    kind = PositionKind.RELATIVE

    def __init__(self, reference_id, target_id, position, velocity=(0.0, 0.0, 0.0),
                 orientation=(1.0, 0.0, 0.0, 0.0), angular_velocity=(0.0, 0.0, 0.0),
                 covariance=None, *, frame_type=1, frame_id=None):
        self.reference_id = reference_id
        self.target_id = target_id
        self.position = tuple(float(v) for v in position)
        self.velocity = tuple(float(v) for v in velocity)
        self.orientation = tuple(float(v) for v in orientation)  # [w, x, y, z]
        self.angular_velocity = tuple(float(v) for v in angular_velocity)
        self.covariance = tuple(float(v) for v in (covariance if covariance is not None
                                                   else [0.0] * 36))
        self.frame_type = int(frame_type)
        self.frame_id = frame_id if frame_id is not None else f"{reference_id}_body"

    def to_dict(self):
        return {"type": "relative",
                "reference_id": self.reference_id, "target_id": self.target_id,
                "frame_type": self.frame_type, "frame_id": self.frame_id,
                "position": list(self.position),
                "velocity": list(self.velocity),
                "orientation": list(self.orientation),
                "angular_velocity": list(self.angular_velocity),
                "covariance": list(self.covariance)}

    @classmethod
    def from_dict(cls, d):
        """Build from a recording-dict position (see to_dict / read_bag)."""
        return cls(d.get("reference_id", ""), d.get("target_id", ""), d["position"],
                   velocity=d.get("velocity", (0.0, 0.0, 0.0)),
                   orientation=d.get("orientation", (1.0, 0.0, 0.0, 0.0)),
                   angular_velocity=d.get("angular_velocity", (0.0, 0.0, 0.0)),
                   covariance=d.get("covariance"),
                   frame_type=d.get("frame_type", 1),
                   frame_id=d.get("frame_id"))


# ---------------------------------------------------------------------------
# Geometry hierarchy — RViz-style visualization_msgs/Marker
# ---------------------------------------------------------------------------

class Geometry(ABC):
    """Base class for object geometry (visualization_msgs/Marker)."""

    @abstractmethod
    def to_dict(self) -> dict:
        raise NotImplementedError

    @staticmethod
    def _pose_dict(pose):
        pose = pose or {}
        return {"position": [float(v) for v in pose.get("position", (0.0, 0.0, 0.0))],
                "orientation": [float(v) for v in pose.get("orientation", (1.0, 0.0, 0.0, 0.0))]}


class PrimitiveGeometry(Geometry):
    """Basic geometry defined with ROS messages: cube, sphere, cylinder, ..."""

    def __init__(self, marker_type="cube", scale=(1.0, 1.0, 1.0), color=(1.0, 1.0, 1.0, 1.0),
                 pose=None, ns="", id=0, text="", frame_id=""):
        self.marker_type = marker_type
        self.scale = tuple(float(v) for v in scale)
        self.color = tuple(float(v) for v in color)
        self.pose = pose
        self.ns = ns
        self.id = int(id)
        self.text = text
        self.frame_id = frame_id

    def to_dict(self):
        d = {"type": self.marker_type,
             "scale": list(self.scale), "color": list(self.color),
             "pose": self._pose_dict(self.pose),
             "ns": self.ns, "id": self.id}
        if self.text:
            d["text"] = self.text
        if self.frame_id:
            d["frame_id"] = self.frame_id
        return d

    @classmethod
    def from_dict(cls, d):
        """Build from a recording-dict geometry (see to_dict / read_bag)."""
        return cls(d.get("type", "cube"), scale=d.get("scale", (1.0, 1.0, 1.0)),
                   color=d.get("color", (1.0, 1.0, 1.0, 1.0)), pose=d.get("pose"),
                   ns=d.get("ns", ""), id=d.get("id", 0), text=d.get("text", ""),
                   frame_id=d.get("frame_id", ""))


class MeshGeometry(Geometry):
    """MESH_RESOURCE marker — an address to a mesh file (glTF/GLB render directly
    in the app; STL/DAE addresses are stored but need external conversion)."""

    def __init__(self, mesh_resource, scale=(1.0, 1.0, 1.0), color=(1.0, 1.0, 1.0, 1.0),
                 pose=None, ns="", id=0, text="", mesh_use_embedded_materials=False,
                 frame_id=""):
        self.mesh_resource = mesh_resource
        self.scale = tuple(float(v) for v in scale)
        self.color = tuple(float(v) for v in color)
        self.pose = pose
        self.ns = ns
        self.id = int(id)
        self.text = text
        self.mesh_use_embedded_materials = bool(mesh_use_embedded_materials)
        self.frame_id = frame_id

    def to_dict(self):
        d = {"type": "mesh", "mesh_resource": self.mesh_resource,
             "scale": list(self.scale), "color": list(self.color),
             "pose": self._pose_dict(self.pose),
             "ns": self.ns, "id": self.id}
        if self.text:
            d["text"] = self.text
        if self.mesh_use_embedded_materials:
            d["mesh_use_embedded_materials"] = True
        if self.frame_id:
            d["frame_id"] = self.frame_id
        return d

    @classmethod
    def from_dict(cls, d):
        """Build from a recording-dict geometry (see to_dict / read_bag)."""
        return cls(d.get("mesh_resource", ""), scale=d.get("scale", (1.0, 1.0, 1.0)),
                   color=d.get("color", (1.0, 1.0, 1.0, 1.0)), pose=d.get("pose"),
                   ns=d.get("ns", ""), id=d.get("id", 0), text=d.get("text", ""),
                   mesh_use_embedded_materials=d.get("mesh_use_embedded_materials", False),
                   frame_id=d.get("frame_id", ""))


def position_from_dict(d):
    """Build a Position instance from a recording-dict position (None -> None)."""
    if not d:
        return None
    kind = d.get("type")
    if kind == "ephemeris":
        return EphemerisPosition.from_dict(d)
    if kind == "relative":
        return RelativePosition.from_dict(d)
    raise ValueError(f"unknown position type {kind!r} (ephemeris | relative)")


def geometry_from_dict(d):
    """Build a Geometry instance from a recording-dict geometry (None -> None)."""
    if not d:
        return None
    kind = d.get("type")
    if kind == "mesh":
        return MeshGeometry.from_dict(d)
    if kind in MARKER_TYPES:
        return PrimitiveGeometry.from_dict(d)
    raise ValueError(f"unknown geometry type {kind!r}")


# ---------------------------------------------------------------------------
# Recording entries
# ---------------------------------------------------------------------------

class Recordable(ABC):
    """Base for timestamped recording entries."""

    def __init__(self, t):
        self.t = float(t)

    @abstractmethod
    def to_dict(self) -> dict:
        raise NotImplementedError


class Event(Recordable):
    """One missionviz_msgs/Event on the reserved /mviz/events topic.

    `shape` / `color` style the event's timeline marker (and its kind group
    in the app): shape is one of circle|square|triangle|diamond|star|cross|
    pentagon|hexagon, color a CSS hex string ("#rrggbb" or "#rrggbbaa").
    Empty means "not specified" — the app default applies. The
    EventStyleRule enforces that all events of the same kind group share
    the same non-empty shape and color values.
    """

    def __init__(self, t, name, kind="", position=None, shape="", color=""):
        super().__init__(t)
        self.name = name
        self.kind = kind
        self.position = position  # Position instance or None
        self.shape = shape
        self.color = color

    def to_dict(self):
        d = {"t": self.t, "name": self.name, "kind": self.kind}
        if self.position is not None:
            d["position"] = self.position.to_dict()
        if self.shape:
            d["shape"] = self.shape
        if self.color:
            d["color"] = self.color
        return d


class Segment:
    """A named mission phase, carried in the latched RecordingMeta."""

    def __init__(self, name, t_start, t_end):
        self.name = name
        self.t_start = float(t_start)
        self.t_end = float(t_end)

    def to_dict(self):
        return {"name": self.name, "t_start": self.t_start, "t_end": self.t_end}


class DataTopic:
    """A free-form data topic under its OWN structure (never under /mviz/).

    `kind` selects the display kind and ROS message type (scalar, text,
    quaternion, matrix, ephemeris, relative_state); `series` is
    a dict with a "t" column plus the value columns (numpy arrays welcome).
    `dark` is an optional list of (t1, t2) pairs — periods during which the
    topic sends no message; each boundary must be an actual sample time and
    no sample may fall strictly between them (enforced by the DarkRule), so
    readers know not to interpolate across the gap.
    """

    KINDS = ("quaternion", "scalar", "text", "matrix",
             "ephemeris", "relative_state")

    def __init__(self, path, kind, series, *, name="", units="", frame="",
                 t_start=None, t_end=None, const=False, interp="", max_points=0,
                 dark=None):
        if kind not in self.KINDS:
            raise ValueError(f"unknown topic kind {kind!r} (one of {self.KINDS})")
        if "t" not in series:
            raise ValueError(f"topic {path!r}: series needs a 't' column")
        self.path = normalize_path(path)
        self.kind = kind
        self.name = name
        self.units = units
        self.frame = frame
        self.series = series
        t = series["t"]
        self.t_start = float(t_start if t_start is not None else min(t))
        self.t_end = float(t_end if t_end is not None else max(t))
        self.const = bool(const)
        self.interp = interp
        self.max_points = int(max_points)
        # Dark periods: [(t1, t2), ...] during which the topic sends no
        # message. Structure is validated here (well-defined pairs of finite
        # numbers); semantics (boundaries are real sample times, no samples
        # strictly inside, ordering, overlap, bounds) are enforced by the
        # DarkRule at generate() time.
        self.dark = []
        for entry in (dark or []):
            try:
                a, b = entry
            except (TypeError, ValueError):
                raise ValueError(f"topic {path!r}: dark entries must be (t1, t2) "
                                 f"pairs, got {entry!r}") from None
            a, b = float(a), float(b)
            if not (math.isfinite(a) and math.isfinite(b)):
                raise ValueError(f"topic {path!r}: dark times must be finite, "
                                 f"got ({a}, {b})")
            self.dark.append((a, b))

    def to_dict(self):
        d = {"path": self.path, "name": self.name, "type": self.kind,
             "units": self.units, "frame": self.frame,
             "t_start": self.t_start, "t_end": self.t_end,
             "const": self.const, "interp": self.interp,
             "max_points": self.max_points, "series": self.series}
        if self.dark:
            d["dark"] = [[a, b] for a, b in self.dark]
        return d


class Snapshot(Recordable):
    """One missionviz_msgs/Object snapshot of an object at time `t`."""

    def __init__(self, t, position=None, geometry=None, state=State.ACTIVE,
                 label=None, parent=None):
        super().__init__(t)
        self.position = position    # Position instance or None (abstract)
        self.geometry = geometry    # Geometry instance or None
        self.state = State(state)
        self.label = label
        self.parent = parent

    def to_dict(self):
        d = {"t": self.t, "state": int(self.state),
             "position": self.position.to_dict() if self.position is not None else None,
             "geometry": self.geometry.to_dict() if self.geometry is not None else None}
        if self.label is not None:
            d["label"] = self.label
        if self.parent is not None:
            d["parent"] = self.parent
        return d


class MissionObject:
    """An object: a time series of snapshots on /mviz/objects, plus its
    topic subscriptions on the reserved /mviz/objects/<id>/topics subtopic.

    Subscriptions are TIME-VARYING: `connections` holds one full topic list
    per record (see set_topics/connect/disconnect); every change of the list
    during the recording must be recorded at its timestamp.

    `parent` builds the OBJECT tree (labels/ownership) — not the position/TF
    tree, which comes from RelativePosition reference_id/target_id.
    """

    def __init__(self, id, label=None, parent=None):
        self.id = id
        self.label = label if label is not None else id
        self.parent = parent if parent is not None else ""
        self.snapshots: list[Snapshot] = []
        self.connections: list[tuple[float, list[str]]] = []

    def add_snapshot(self, t, position=None, geometry=None, state=State.ACTIVE,
                     label=None, parent=None) -> Snapshot:
        snap = Snapshot(t, position=position, geometry=geometry, state=state,
                        label=label, parent=parent)
        self.snapshots.append(snap)
        return snap

    def set_topics(self, t, *paths) -> None:
        """Record the COMPLETE subscription list at time `t`.

        The format stores full lists, not deltas: every call appends one
        TopicList message on /mviz/objects/<id>/topics containing the entire
        list of topic paths the object is subscribed to from `t` on, until
        the next record. **Every subscription change during the recording
        must be recorded with a new call** — the active list at any time is
        the latest record at or before that time (empty before the first).
        """
        self.connections.append((float(t), [normalize_path(p) for p in paths]))

    def topics_at(self, t) -> list[str]:
        """The active subscription list at time `t`: the latest record at or
        before `t` (empty list before the first record)."""
        best_t, best = None, []
        for ct, paths in self.connections:
            if ct <= t and (best_t is None or ct >= best_t):
                best_t, best = ct, paths
        return list(best)

    def connect(self, t, *paths) -> None:
        """Subscribe to additional topics at time `t`.

        Convenience around set_topics(): records a new full list = the active
        list at `t` plus `paths` (duplicates removed, order preserved).
        """
        new = list(dict.fromkeys([*self.topics_at(t),
                                  *[normalize_path(p) for p in paths]]))
        self.set_topics(t, *new)

    def disconnect(self, t, *paths) -> None:
        """Unsubscribe from topics at time `t`.

        Convenience around set_topics(): records a new full list = the active
        list at `t` minus `paths`. Disconnecting everything records an empty
        list (the object has no subscriptions from `t` on).
        """
        drop = {normalize_path(p) for p in paths}
        new = [p for p in self.topics_at(t) if p not in drop]
        self.set_topics(t, *new)

    def to_dict(self):
        d = {"id": self.id, "label": self.label, "parent": self.parent or None,
             "samples": [s.to_dict() for s in self.snapshots]}
        if self.connections:
            d["connections"] = {"t": [t for t, _ in self.connections],
                                "topics": [list(paths) for _, paths in self.connections]}
        return d


# ---------------------------------------------------------------------------
# The recording
# ---------------------------------------------------------------------------

class Recording:
    """A MissionViz recording (schema 3.0-bag): the user-facing data container.

    Define the data with the add_* methods, then call `generate()` — the
    orchestrator polices the MissionViz rules and the translator writes the
    .bag file.
    """

    SCHEMA_VERSION = "3.0-bag"

    def __init__(self, name, epoch, duration_s):
        self.name = name
        self.epoch = epoch              # ISO-8601 UTC; t = 0 is the epoch
        self.duration_s = float(duration_s)
        self.events: list[Event] = []
        self.segments: list[Segment] = []
        self.topics: list[DataTopic] = []
        self.objects: list[MissionObject] = []

    # -- construction --------------------------------------------------------
    def add_event(self, event: Event) -> Event:
        self.events.append(event)
        return event

    def add_event_at(self, absolute, name, kind="", position=None) -> Event:
        """Add an event given its ABSOLUTE time instead of `t`.

        `absolute` is an ISO-8601 string (e.g. "2026-03-01T14:05:00Z") or a
        `datetime`; `t` is computed as seconds since this recording's epoch
        (see `t_from_absolute`), and the event message is created with that
        `t` — the same message `add_event(Event(t, ...))` would produce.
        """
        return self.add_event(Event(t_from_absolute(absolute, self.epoch), name, kind,
                                    position=position))

    def add_segment(self, segment: Segment) -> Segment:
        self.segments.append(segment)
        return segment

    def add_topic(self, topic: DataTopic) -> DataTopic:
        self.topics.append(topic)
        return topic

    def add_object(self, obj: MissionObject) -> MissionObject:
        self.objects.append(obj)
        return obj

    def object(self, object_id: str) -> MissionObject:
        """Look up an object by id (raises KeyError if absent)."""
        for o in self.objects:
            if o.id == object_id:
                return o
        raise KeyError(object_id)

    # -- input ---------------------------------------------------------------
    @classmethod
    def from_dict(cls, d):
        """Build a Recording from a recording dict (the to_dict() shape, e.g.
        produced by read_bag()). Builds through the public add_* API, so the
        result can be inspected, modified and re-generated with generate()."""
        rec = cls(d["name"], d["epoch"], d["duration_s"])
        for s in d.get("segments", []):
            rec.add_segment(Segment(s["name"], s["t_start"], s["t_end"]))
        for e in d.get("events", []):
            rec.add_event(Event(e["t"], e["name"], e.get("kind", ""),
                                position=position_from_dict(e.get("position")),
                                shape=e.get("shape", ""), color=e.get("color", "")))
        for t in d.get("topics", []):
            rec.add_topic(DataTopic(t["path"], t["type"], t["series"],
                                    name=t.get("name", ""), units=t.get("units", ""),
                                    frame=t.get("frame", ""), t_start=t.get("t_start"),
                                    t_end=t.get("t_end"), const=t.get("const", False),
                                    interp=t.get("interp", ""),
                                    max_points=t.get("max_points", 0),
                                    dark=t.get("dark")))
        for o in d.get("objects", []):
            obj = MissionObject(o["id"], o.get("label"), o.get("parent"))
            for s in o.get("samples", []):
                obj.add_snapshot(s["t"], position=position_from_dict(s.get("position")),
                                 geometry=geometry_from_dict(s.get("geometry")),
                                 state=s.get("state", 0), label=s.get("label"),
                                 parent=s.get("parent"))
            conn = o.get("connections")
            if conn:
                for ct, paths in zip(conn["t"], conn["topics"]):
                    obj.set_topics(ct, *paths)
            rec.add_object(obj)
        return rec

    @classmethod
    def from_bag(cls, path, *, typestore=None):
        """Import a MissionViz .bag file back into a Recording (reverse of
        generate()): read it, treat the information, re-generate it."""
        from .reader import read_bag
        return cls.from_dict(read_bag(path, typestore=typestore))

    # -- output --------------------------------------------------------------
    def to_dict(self) -> dict:
        """The recording-dict shape consumed by the translator's write_bag()."""
        return {"schema_version": self.SCHEMA_VERSION,
                "name": self.name, "epoch": self.epoch,
                "duration_s": float(self.duration_s),
                "events": [e.to_dict() for e in self.events],
                "segments": [s.to_dict() for s in self.segments],
                "topics": [t.to_dict() for t in self.topics],
                "objects": [o.to_dict() for o in self.objects]}

    def generate(self, out_path, *, orchestrator=None):
        """Police the rules, then translate this recording to a .bag file.

        Raises RuleViolationError (nothing is written) if any rule fails.
        Pass a custom `orchestrator` (Orchestrator subclass) to change the
        rule set or the translator.
        """
        from .orchestrator import MissionVizOrchestrator
        orch = orchestrator if orchestrator is not None else MissionVizOrchestrator()
        return orch.generate(self, out_path)
