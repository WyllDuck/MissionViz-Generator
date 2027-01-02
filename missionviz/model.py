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

Position storage: users give each snapshot the position it has at that time
(`add_snapshot(t, position=...)`, any rate) — the API is unchanged. At
`to_dict()`/`generate()` time the module extracts the position series into
generated, STORED topics under /mviz/tf/<id>[/n] (one per position
segment, declared in /mviz/meta) and links the object to them by address
through tf_refs records (written as TFRef messages on
/mviz/objects/<id>/tf). Object snapshots are emitted only on change
(born, label, parent, state, geometry) — position-only updates produce no
Object message.
"""

from abc import ABC, abstractmethod
from datetime import datetime, timezone
from enum import IntEnum
import math
import re

from missionviz_msgs.bagio import (STATE_ACTIVE, STATE_DEACTIVATED, STATE_IDLE,
                                   POSITION_NONE, POSITION_EPHEMERIS, POSITION_RELATIVE,
                                   MARKER_TYPES, normalize_path, tf_topic,
                                   subtf_topic, TF_PREFIX)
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
    IDLE = STATE_IDLE                # 2 — alive but not drawn (idle period)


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
                 dark=None, generated=False):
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
        self.generated = bool(generated)  # system-generated position topic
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
        if self.generated:
            d["generated"] = True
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
        # Position is NOT part of the snapshot dict shape: it is stored in
        # the generated position topics (see MissionObject.position_samples).
        d = {"t": self.t, "state": int(self.state),
             "geometry": self.geometry.to_dict() if self.geometry is not None else None}
        if self.label is not None:
            d["label"] = self.label
        if self.parent is not None:
            d["parent"] = self.parent
        return d


# ---------------------------------------------------------------------------
# Position storage helpers — generated topics + link records
# ---------------------------------------------------------------------------

_EPHEMERIS_METADATA = ("frame", "time_system", "center_body", "propagator",
                       "object_id", "frame_id")
_RELATIVE_METADATA = ("frame_type", "reference_id", "target_id", "frame_id")


def _collapse(values):
    """One scalar when every sample agrees, else the per-sample list
    (mirrors the reader's series decoding)."""
    if not values:
        return []
    first = values[0]
    return first if all(v == first for v in values) else list(values)


def _tf_segment_key(pos: Position):
    """Segment identity of a position sample: kind only for ephemeris
    (frame may vary per sample inside a segment), kind + reference identity
    for relative positions."""
    if isinstance(pos, RelativePosition):
        return ("relative", pos.reference_id, pos.target_id,
                pos.frame_type, pos.frame_id)
    return ("ephemeris",)


def _runs_of(samples: list[tuple[float, Position]]) -> list[list[tuple[float, Position]]]:
    """Segment a position-sample series into contiguous runs sharing the same
    position description (kind + reference identity) — the grouping the format
    uses for TF segments (main TFs and sub-TFs alike)."""
    runs: list[list[tuple[float, Position]]] = []
    for sample in samples:
        key = _tf_segment_key(sample[1])
        if not runs or _tf_segment_key(runs[-1][-1][1]) != key:
            runs.append([])
        runs[-1].append(sample)
    return runs


def _generated_topic_dict(path_base: str, label_base: str, index: int, run: list,
                          t_start=None, t_end=None) -> dict:
    """The recording-dict entry for one stored generated TF topic (one
    segment of a main TF or of a sub-TF). `path_base`/`label_base` identify
    the frame; `t_start`/`t_end` override the window (default: the run's
    sample bounds)."""
    first = run[0][1]
    ts = [t for t, _ in run]
    if isinstance(first, EphemerisPosition):
        kind, units = "ephemeris", "m,m/s,m/s^2"
        series = {
            "t": ts,
            "position": [list(p.position) for _, p in run],
            "velocity": [list(p.velocity) for _, p in run],
            "acceleration": [list(p.acceleration) for _, p in run],
            "orientation": [list(p.orientation) for _, p in run],
            "angular_velocity": [list(p.angular_velocity) for _, p in run],
            "covariance": [list(p.covariance) for _, p in run],
            "frame": _collapse([p.frame for _, p in run]),
            "time_system": _collapse([p.time_system for _, p in run]),
            "center_body": _collapse([p.center_body for _, p in run]),
            "propagator": _collapse([p.propagator for _, p in run]),
            "object_id": _collapse([p.object_id for _, p in run]),
            "frame_id": _collapse([p.frame_id for _, p in run]),
        }
    else:
        kind, units = "relative_state", "m,m/s,1"
        series = {
            "t": ts,
            "position": [list(p.position) for _, p in run],
            "velocity": [list(p.velocity) for _, p in run],
            "orientation": [list(p.orientation) for _, p in run],
            "angular_velocity": [list(p.angular_velocity) for _, p in run],
            "covariance": [list(p.covariance) for _, p in run],
            "frame_type": _collapse([p.frame_type for _, p in run]),
            "reference_id": _collapse([p.reference_id for _, p in run]),
            "target_id": _collapse([p.target_id for _, p in run]),
            "frame_id": _collapse([p.frame_id for _, p in run]),
        }
    path = path_base if index <= 1 else f"{path_base}/{index}"
    return {"path": path,
            "name": label_base if index == 1 else f"{label_base} #{index}",
            "type": kind, "units": units, "frame": first.frame_id,
            "t_start": float(t_start if t_start is not None else ts[0]),
            "t_end": float(t_end if t_end is not None else ts[-1]),
            "const": False, "interp": "", "max_points": 0,
            "series": series, "generated": True}


def _series_row(series: dict, name: str, i: int, n: int, default=None):
    """Row `i` of a series column that may be collapsed to a scalar."""
    v = series.get(name, default)
    if isinstance(v, list) and len(v) == n:
        return v[i]
    return v


def _tf_from_series_row(td: dict, i: int):
    """Rebuild a Position model object from row `i` of a generated
    position topic dict (used by Recording.from_dict)."""
    s = td["series"]
    n = len(s["t"])
    if td["type"] == "ephemeris":
        return EphemerisPosition(
            _series_row(s, "position", i, n),
            velocity=_series_row(s, "velocity", i, n, (0.0, 0.0, 0.0)),
            acceleration=_series_row(s, "acceleration", i, n, (0.0, 0.0, 0.0)),
            orientation=_series_row(s, "orientation", i, n, (1.0, 0.0, 0.0, 0.0)),
            angular_velocity=_series_row(s, "angular_velocity", i, n, (0.0, 0.0, 0.0)),
            covariance=_series_row(s, "covariance", i, n),
            frame=_series_row(s, "frame", i, n, 1),
            time_system=_series_row(s, "time_system", i, n, 0),
            center_body=_series_row(s, "center_body", i, n, "EARTH"),
            frame_id=_series_row(s, "frame_id", i, n, "ecef"),
            object_id=_series_row(s, "object_id", i, n, ""),
            propagator=_series_row(s, "propagator", i, n, ""))
    return RelativePosition(
        _series_row(s, "reference_id", i, n, ""),
        _series_row(s, "target_id", i, n, ""),
        _series_row(s, "position", i, n),
        velocity=_series_row(s, "velocity", i, n, (0.0, 0.0, 0.0)),
        orientation=_series_row(s, "orientation", i, n, (1.0, 0.0, 0.0, 0.0)),
        angular_velocity=_series_row(s, "angular_velocity", i, n, (0.0, 0.0, 0.0)),
        covariance=_series_row(s, "covariance", i, n),
        frame_type=_series_row(s, "frame_type", i, n, 1),
        frame_id=_series_row(s, "frame_id", i, n))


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
        # Canonical position series: (t, Position) samples. add_snapshot()
        # appends here when a position is given; from_dict() rebuilds it from
        # the stored generated topics via the object's tf_refs links.
        # to_dict() segments this series into the stored /mviz/tf/<id>
        # topics + tf_refs link records.
        self.position_samples: list[tuple[float, Position]] = []
        # Sub-TF specs (frames with no object of their own, connected to this
        # object via its topics list): {name, samples, t_start, t_end}.
        # add_tf() appends here; to_dict()/generated_tf_topics() derive the
        # stored /mviz/tf/<name> topics; from_dict() rebuilds them.
        self.sub_tfs: list[dict] = []

    def add_snapshot(self, t, position=None, geometry=None, state=None,
                     label=None, parent=None) -> Snapshot:
        # State is STICKY like label/parent: omitting it means "unchanged"
        # (the previous snapshot's state; ACTIVE for the first snapshot) —
        # so position-only updates during an idle period do NOT accidentally
        # reactivate the object. Pass State.ACTIVE / State.IDLE /
        # State.DEACTIVATED explicitly to change the state.
        if state is None:
            state = self.snapshots[-1].state if self.snapshots else State.ACTIVE
        snap = Snapshot(t, position=position, geometry=geometry, state=state,
                        label=label, parent=parent)
        self.snapshots.append(snap)
        if position is not None:
            self.position_samples.append((float(t), position))
        return snap

    def add_tf(self, name, samples, t_start=None, t_end=None, connect_at=None) -> dict:
        """Declare a SUB-TF — a frame with no object of its own — connected to
        this object through its topics list (e.g. a temperature-sensor frame
        on a heatshield). The module generates the stored topic
        /mviz/tf/<name> (segmented like a main TF if the position description
        changes mid-recording), declares it in /mviz/meta with full TopicInfo,
        and records the topics-list connection.

        `samples` is a single Position (static frame) or a list of
        (t, Position) pairs. `t_start`/`t_end` declare the frame's lifetime
        (defaults: first sample time / the recording duration). `connect_at`
        is when the sub-TF joins the topics list (default: t_start). The
        sub-TF must not be any object's main TF — names are validated by the
        orchestrator's TFRule at generate() time.
        """
        if not isinstance(name, str) or not name or "/" in name or name.isdigit():
            raise ValueError(f"sub-TF name {name!r} must be a non-empty path segment "
                             f"(no '/', not all digits)")
        if isinstance(samples, Position):
            t0 = float(t_start if t_start is not None else 0.0)
            samples = [(t0, samples)]
        samples = [(float(t), pos) for t, pos in samples]
        if not samples:
            raise ValueError(f"sub-TF {name!r} needs at least one position sample")
        for _t, pos in samples:
            if not isinstance(pos, Position):
                raise ValueError(f"sub-TF {name!r} @ t={_t}: sample must be a Position "
                                 f"(EphemerisPosition/RelativePosition)")
        spec = {"name": name, "samples": samples,
                "t_start": None if t_start is None else float(t_start),
                "t_end": None if t_end is None else float(t_end)}
        self.sub_tfs.append(spec)
        # Record the topics-list connection (one full-list record carrying
        # every segment path of this sub-TF).
        runs = _runs_of(samples)
        base = subtf_topic(name)
        paths = [base if i == 1 else f"{base}/{i}" for i in range(1, len(runs) + 1)]
        cat = connect_at if connect_at is not None else (
            spec["t_start"] if spec["t_start"] is not None else min(t for t, _ in samples))
        self.connect(float(cat), *paths)
        return spec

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

    def _tf_runs(self) -> list[list[tuple[float, Position]]]:
        """Segment the canonical position series into contiguous runs that
        share the same position description (kind + reference identity) —
        the same grouping the format uses for TF segments."""
        return _runs_of(self.position_samples)

    def _on_change_samples(self) -> list[dict]:
        """Snapshot dicts emitted to the bag: ONLY on change. An Object
        message is written when a non-position field effectively changes
        (born, label, parent, state, geometry) — position-only updates
        produce no Object message (their samples live in the generated
        position topics). Label/parent/geometry are sticky (None = keep the
        previous effective value), state is per snapshot."""
        out = []
        last_key = None
        last_geom = None
        for s in self.snapshots:
            eff_label = s.label if s.label is not None else self.label
            eff_parent = s.parent if s.parent is not None else self.parent
            eff_geom = s.geometry.to_dict() if s.geometry is not None else last_geom
            key = (eff_label, eff_parent, int(s.state), repr(eff_geom))
            if last_key is not None and key == last_key:
                continue  # position-only (or redundant) update — no message
            out.append(s.to_dict())
            last_key = key
            if s.geometry is not None:
                last_geom = eff_geom
        return out

    def to_dict(self):
        d = {"id": self.id, "label": self.label, "parent": self.parent or None,
             "samples": self._on_change_samples()}
        runs = self._tf_runs()
        if runs:
            # Link records: one per segment, at the segment's first sample
            # time, pointing at the segment's stored generated topic.
            d["tf_refs"] = {
                "t": [run[0][0] for run in runs],
                "topics": [tf_topic(self.id, i) for i in range(1, len(runs) + 1)],
            }
        elif self.snapshots:
            # Abstract object (no main TF): one empty-address link record at
            # born — marks "no main TF" and anchors the object's position in
            # the recording-dict order (every object writes a TFRef record).
            d["tf_refs"] = {"t": [self.snapshots[0].t], "topics": [""]}
        if self.connections:
            d["connections"] = {"t": [t for t, _ in self.connections],
                                "topics": [list(paths) for _, paths in self.connections]}
        return d

    def generated_tf_topics(self, duration_s=None) -> list[dict]:
        """The stored generated TF topic dicts for this object: one per main-TF
        segment plus one per sub-TF segment, declared in /mviz/meta with full
        TopicInfo. Sub-TF windows default to [first sample, duration_s]."""
        topics = [_generated_topic_dict(tf_topic(self.id), "main tf", i, run)
                  for i, run in enumerate(self._tf_runs(), 1)]
        for spec in self.sub_tfs:
            samples = spec["samples"]
            ts_all = [t for t, _ in samples]
            t_start = spec["t_start"] if spec["t_start"] is not None else min(ts_all)
            t_end = spec["t_end"]
            if t_end is None:
                t_end = duration_s if duration_s is not None else max(ts_all)
            base = subtf_topic(spec["name"])
            for i, run in enumerate(_runs_of(samples), 1):
                topics.append(_generated_topic_dict(base, spec["name"], i, run,
                                                    t_start=t_start, t_end=t_end))
        return topics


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
                                    dark=t.get("dark"),
                                    generated=t.get("generated", False)))
        by_path = {normalize_path(t["path"]): t for t in d.get("topics", [])}
        # Main-TF addresses (TFRef-linked by any object) — generated /mviz/tf/
        # topics connected via a topics list but NOT main-linked are sub-TFs.
        main_linked = {normalize_path(a) for o2 in d.get("objects", [])
                       for a in (o2.get("tf_refs") or {}).get("topics", []) if a}
        claimed_subtf: set[str] = set()  # first connecting object owns the spec
        for o in d.get("objects", []):
            obj = MissionObject(o["id"], o.get("label"), o.get("parent"))
            for s in o.get("samples", []):
                # Snapshots carry no position in the dict shape — position
                # lives in the generated topics, joined below via the links.
                obj.add_snapshot(s["t"],
                                 geometry=geometry_from_dict(s.get("geometry")),
                                 state=s.get("state", 0), label=s.get("label"),
                                 parent=s.get("parent"))
            refs = o.get("tf_refs")
            if refs:
                # Rebuild the canonical position series from the linked
                # generated topics (link order = time order).
                for addr in refs.get("topics", []):
                    if not addr:
                        continue  # "" record: no position from that time on
                    td = by_path.get(normalize_path(addr))
                    if td is None or td.get("type") not in ("ephemeris", "relative_state"):
                        continue  # dangling/invalid link — ignored (reader reports it)
                    n = len(td["series"]["t"])
                    for i in range(n):
                        obj.position_samples.append(
                            (float(td["series"]["t"][i]), _tf_from_series_row(td, i)))
            conn = o.get("connections")
            if conn:
                for ct, paths in zip(conn["t"], conn["topics"]):
                    obj.set_topics(ct, *paths)
            # Rebuild sub-TF specs: generated /mviz/tf/ topics connected to
            # this object that no object main-links. The FIRST object (in
            # recording order) connecting to a shared sub-TF owns the spec.
            # Spec order = first-appearance order in the topics-list records
            # (the order add_tf/connect listed the paths) — a sorted() sweep
            # would lose it and change the generated-topic emission order.
            seen_paths: set[str] = set()
            ordered_paths: list[str] = []
            for _ct, paths in obj.connections:
                for p in paths:
                    np = normalize_path(p)
                    if np not in seen_paths:
                        seen_paths.add(np)
                        ordered_paths.append(np)
            groups: dict[str, list[str]] = {}
            for pth in ordered_paths:
                if not pth.startswith(TF_PREFIX + "/") or pth in main_linked:
                    continue
                td = by_path.get(pth)
                if td is None or not td.get("generated"):
                    continue
                base = pth[len(TF_PREFIX) + 1:]
                m = re.match(r"^(.*?)(?:/\d+)?$", base)
                name = m.group(1)
                if name in claimed_subtf:
                    continue
                groups.setdefault(name, []).append(pth)
            for name, paths in groups.items():
                seg_topics = [by_path[pth] for pth in paths]
                samples = []
                for td in seg_topics:
                    n = len(td["series"]["t"])
                    for i in range(n):
                        samples.append((float(td["series"]["t"][i]),
                                        _tf_from_series_row(td, i)))
                samples.sort(key=lambda s: s[0])
                obj.sub_tfs.append({
                    "name": name, "samples": samples,
                    "t_start": min(float(td["t_start"]) for td in seg_topics),
                    "t_end": max(float(td["t_end"]) for td in seg_topics),
                })
                claimed_subtf.add(name)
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
        """The recording-dict shape consumed by the translator's write_bag().

        Generated position topics are always re-derived from each object's
        canonical position series (deterministic paths + segmentation), so
        read→write round-trips reproduce the same topics and link records."""
        topics = [t.to_dict() for t in self.topics if not t.generated]
        objects = []
        seen_generated: set[str] = set()
        for o in self.objects:
            objects.append(o.to_dict())
            for td in o.generated_tf_topics(self.duration_s):
                if td["path"] in seen_generated:
                    continue  # shared sub-TF already emitted by another object
                seen_generated.add(td["path"])
                topics.append(td)
        return {"schema_version": self.SCHEMA_VERSION,
                "name": self.name, "epoch": self.epoch,
                "duration_s": float(self.duration_s),
                "events": [e.to_dict() for e in self.events],
                "segments": [s.to_dict() for s in self.segments],
                "topics": topics,
                "objects": objects}

    def generate(self, out_path, *, orchestrator=None):
        """Police the rules, then translate this recording to a .bag file.

        Raises RuleViolationError (nothing is written) if any rule fails.
        Pass a custom `orchestrator` (Orchestrator subclass) to change the
        rule set or the translator.
        """
        from .orchestrator import MissionVizOrchestrator
        orch = orchestrator if orchestrator is not None else MissionVizOrchestrator()
        return orch.generate(self, out_path)
