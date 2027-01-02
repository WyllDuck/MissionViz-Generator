"""Read a MissionViz ROS1 .bag back into a recording dict or model objects.

The reverse direction of the translator: `read_bag()` parses a .bag file into
exactly the recording-dict shape `write_bag()` consumes, so a recording can be
loaded, inspected, modified and re-generated (round-trip)::

    from missionviz import read_bag, Recording

    d   = read_bag("launch.bag")            # dict level — every field preserved
    rec = Recording.from_bag("launch.bag")  # model level — class instances
    rec.generate("copy.bag")                # re-write after changes

Reading mirrors the MissionViz app reader:

- A bag without /mviz/meta, whose /mviz/meta definition does not match this
  schema, or without the /mviz/objects stream is NOT a MissionViz recording
  and is refused with a clear ValueError.
- User errors inside an otherwise valid bag are reported as plain-text lines
  in the returned dict's `parse_errors` list and the offending information is
  ignored — errors are never corrected silently (same policy as the app's
  Console tab). Clean bags carry no `parse_errors` key.
- Times are recovered from the bag nanosecond timestamps (1 ns resolution);
  event times come from the Event.t float64 field, which round-trips exactly.

`read_bag` is lossless at the dict level: read → write reproduces the bag
byte-for-byte (the writer is deterministic and the dict preserves message
order). The model classes represent the same information as class instances;
`Recording.from_bag` builds them through the public add_* API.

The same module also provides **BagReader**, the shared LAZY serving reader:
the instance the MissionViz backend loads the bag into and serves the
frontend from. It reads the catalog, events, objects (with lifecycle
derivations and generated /mviz/tf/<id> position topics) and connections
eagerly, and topic series windows (`read_window`) and raw message text
(`read_topic_text` / `read_topic_message`) lazily on demand — the
`rostopic list`/`info`/`echo` equivalents. Both APIs share the format
guards above; user errors are reported as plain-text parse_errors lines and
the offending information is ignored, never corrected.
"""

import hashlib
import json
import math
import re
import threading
from pathlib import Path

import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.serde import SerdeError
from rosbags.typesys.base import Nodetype
from rosbags.typesys.msg import normalize_msgtype, denormalize_msgtype

from missionviz_msgs.bagio import (KIND_FOR_ROS_TYPE, META_TOPIC, EVENTS_TOPIC,
                                   OBJECTS_TOPIC, MARKER_TYPE_NAMES, STATE_ACTIVE,
                                   STATE_DEACTIVATED, STATE_IDLE, POSITION_NONE, POSITION_EPHEMERIS,
                                   POSITION_RELATIVE, TF_PREFIX, connections_topic,
                                   tf_link_topic, normalize_path)
from missionviz_msgs.matrix import MATRIX_ROS_TYPE, matrix_from_message
from missionviz_msgs.types import get_typestore, epoch_to_ns

__all__ = ["read_bag", "BagReader"]

TOPIC_LIST_ROS_TYPE = "missionviz_msgs/TopicList"
TF_REF_ROS_TYPE = "missionviz_msgs/TFRef"
_CONNECTIONS_RE = re.compile("^" + re.escape(OBJECTS_TOPIC) + r"/([^/]+)/topics$")
_TF_LINK_RE = re.compile("^" + re.escape(OBJECTS_TOPIC) + r"/([^/]+)/tf$")

# Series columns that the writer accepts as scalar-or-per-sample metadata;
# the reader collapses them to a scalar when every sample agrees.
_EPHEMERIS_METADATA = ("frame", "time_system", "center_body", "propagator",
                       "object_id", "frame_id")
_RELATIVE_METADATA = ("frame_type", "reference_id", "target_id", "frame_id")


def _ros1_name(name: str) -> str:
    """Canonical ROS1 spelling ('pkg/Type') for either spelling of a msg type."""
    return denormalize_msgtype(normalize_msgtype(name))


def _collapse(values):
    """One scalar when every sample agrees, else the per-sample list."""
    if not values:
        return []
    first = values[0]
    return first if all(v == first for v in values) else list(values)


def _quat_list(q) -> list[float]:
    """ROS geometry_msgs/Quaternion (x,y,z,w) -> module order [w,x,y,z]."""
    return [float(q.w), float(q.x), float(q.y), float(q.z)]


def _position_dict(m) -> dict | None:
    """Recording-dict position from an Event message (None if none)."""
    kind = int(m.position_kind)
    if kind == POSITION_EPHEMERIS:
        e = m.ephemeris
        d = {"type": "ephemeris",
             "position": [float(e.position.x), float(e.position.y), float(e.position.z)],
             "velocity": [float(e.velocity.x), float(e.velocity.y), float(e.velocity.z)],
             "acceleration": [float(e.acceleration.x), float(e.acceleration.y),
                              float(e.acceleration.z)],
             "orientation": _quat_list(e.orientation),
             "angular_velocity": [float(v) for v in e.angular_velocity],
             "covariance": [float(v) for v in e.covariance],
             "frame": int(e.frame), "time_system": int(e.time_system),
             "center_body": e.center_body, "frame_id": e.header.frame_id,
             "object_id": e.object_id}
        if e.propagator:
            d["propagator"] = e.propagator
        return d
    if kind == POSITION_RELATIVE:
        r = m.relative
        return {"type": "relative",
                "reference_id": r.reference_id, "target_id": r.target_id,
                "frame_type": int(r.frame_type), "frame_id": r.header.frame_id,
                "position": [float(v) for v in r.position],
                "velocity": [float(v) for v in r.velocity],
                "orientation": _quat_list(r.orientation),
                "angular_velocity": [float(v) for v in r.angular_velocity],
                "covariance": [float(v) for v in r.covariance]}
    return None


def _geometry_dict(m) -> dict:
    """Recording-dict geometry from an Object message's marker."""
    g = m.geometry
    name = MARKER_TYPE_NAMES.get(int(g.type))
    if name is None:
        raise ValueError(f"unknown marker type {int(g.type)}")
    d = {"type": name,
         "scale": [float(g.scale.x), float(g.scale.y), float(g.scale.z)],
         "color": [float(g.color.r), float(g.color.g), float(g.color.b), float(g.color.a)],
         "pose": {"position": [float(g.pose.position.x), float(g.pose.position.y),
                               float(g.pose.position.z)],
                  "orientation": _quat_list(g.pose.orientation)},
         "ns": g.ns, "id": int(g.id)}
    if g.mesh_resource:
        d["mesh_resource"] = g.mesh_resource
    if getattr(g, "mesh_use_embedded_materials", False):
        d["mesh_use_embedded_materials"] = True
    if g.text:
        d["text"] = g.text
    if g.header.frame_id:
        d["frame_id"] = g.header.frame_id
    return d


def _read_events(reader, ts, conn, errors) -> list[dict]:
    out = []
    if conn is None:
        return out
    for _, ts_ns, raw in reader.messages(connections=[conn]):
        try:
            m = ts.deserialize_ros1(raw, conn.msgtype)
        except SerdeError:
            errors.append(f"event at bag time {ts_ns}: unreadable message ignored")
            continue
        ev = {"t": float(m.t), "name": m.name, "kind": m.kind}
        if m.shape:
            ev["shape"] = m.shape
        if m.color:
            ev["color"] = m.color
        kind = int(m.position_kind)
        if kind not in (POSITION_NONE, POSITION_EPHEMERIS, POSITION_RELATIVE):
            errors.append(f"event {m.name!r}: invalid position_kind {kind} — position ignored")
        elif kind != POSITION_NONE:
            ev["position"] = _position_dict(m)
        out.append(ev)
    return out


def _read_objects(reader, ts, conn, epoch_ns, errors) -> tuple[list[dict], dict]:
    """Parse the /mviz/objects snapshot stream into object dicts.

    Object-level label/parent come from the first snapshot; a sample carries
    its own label/parent only when it differs (the writer defaults samples to
    the object-level values, so this reconstructs the same messages).
    """
    objects: dict[str, dict] = {}
    order: list[str] = []
    for _, ts_ns, raw in reader.messages(connections=[conn]):
        t = (ts_ns - epoch_ns) / 1e9
        try:
            m = ts.deserialize_ros1(raw, conn.msgtype)
        except SerdeError:
            errors.append(f"object snapshot at T+{t:.3f}s: unreadable message ignored")
            continue
        oid = m.id
        if not oid:
            errors.append(f"object snapshot at T+{t:.3f}s: empty object id — snapshot ignored")
            continue
        obj = objects.get(oid)
        if obj is None:
            obj = objects[oid] = {"id": oid, "label": m.label, "parent": m.parent or None,
                                  "samples": [], "_first_label": m.label,
                                  "_first_parent": m.parent, "_last_state": STATE_ACTIVE}
            order.append(oid)
        state = int(m.state)
        if state not in (STATE_ACTIVE, STATE_DEACTIVATED, STATE_IDLE):
            errors.append(f"object {oid!r} at T+{t:.3f}s: invalid state {state} — "
                          f"previous state kept")
            state = obj["_last_state"]
        obj["_last_state"] = state
        # Position is not part of Object messages: it lives in the generated
        # /mviz/tf/<id> topics, joined via the TFRef link records.
        sample = {"t": t, "state": state, "geometry": None}
        if m.has_geometry:
            try:
                sample["geometry"] = _geometry_dict(m)
            except ValueError as exc:
                errors.append(f"object {oid!r} at T+{t:.3f}s: {exc} — geometry ignored")
        if m.label != obj["_first_label"]:
            sample["label"] = m.label
        if m.parent != obj["_first_parent"]:
            sample["parent"] = m.parent
        obj["samples"].append(sample)
    out = []
    for oid in order:
        obj = objects[oid]
        obj["label"] = obj.pop("_first_label")
        obj["parent"] = obj.pop("_first_parent") or None
        obj.pop("_last_state")
        out.append(obj)
    return out, objects


def _read_tf_refs(reader, ts, connections, objects_by_id, meta, epoch_ns,
                        errors) -> None:
    """Parse the reserved /mviz/objects/<id>/tf TFRef link
    records: the address of each object's active generated position topic."""
    declared = {normalize_path(ti.topic): ti for ti in meta.topics}
    for topic, conn in sorted(connections.items()):
        match = _TF_LINK_RE.match(topic)
        if not match:
            continue
        oid = match.group(1)
        obj = objects_by_id.get(oid)
        if obj is None:
            errors.append(f"{topic}: TF links for unknown object {oid!r} — ignored")
            continue
        if denormalize_msgtype(conn.msgtype) != TF_REF_ROS_TYPE:
            errors.append(f"{topic}: expected {TF_REF_ROS_TYPE}, got "
                          f"{denormalize_msgtype(conn.msgtype)} — TF links ignored")
            continue
        ts_list, addrs = [], []
        for _, ts_ns, raw in reader.messages(connections=[conn]):
            t = (ts_ns - epoch_ns) / 1e9
            try:
                m = ts.deserialize_ros1(raw, conn.msgtype)
            except SerdeError:
                errors.append(f"{topic} at T+{t:.3f}s: unreadable message ignored")
                continue
            addr = normalize_path(m.topic) if m.topic else ""
            if addr:
                ti = declared.get(addr)
                if ti is None:
                    errors.append(f"object {oid!r} @ T+{t:.3f}s: TF link points at "
                                  f"undeclared topic {addr!r} — link ignored")
                    continue
                kind = KIND_FOR_ROS_TYPE.get(_ros1_name(ti.ros_type))
                if kind not in ("ephemeris", "relative_state"):
                    errors.append(f"object {oid!r} @ T+{t:.3f}s: TF link points at "
                                  f"{addr!r} ({kind} topic) — not a position topic, link ignored")
                    continue
            if ts_list and t < ts_list[-1]:
                errors.append(f"object {oid!r} @ T+{t:.3f}s: TF link times must be "
                              f"non-decreasing — record ignored")
                continue
            if ts_list and addr == addrs[-1]:
                errors.append(f"object {oid!r} @ T+{t:.3f}s: re-records an identical position "
                              f"link — record ignored")
                continue
            ts_list.append(t)
            addrs.append(addr)
        if ts_list:
            obj["tf_refs"] = {"t": ts_list, "topics": addrs}
    # generated TF topics must be either main-linked (TFRef) or connected
    # as sub-TFs via a topics list — anything else is reported and ignored
    linked_owner = {a: oid for oid, addrs in
                    ((o["id"], (o.get("tf_refs") or {}).get("topics", []))
                     for o in objects_by_id.values()) for a in addrs if a}
    connected = _connected_paths(objects_by_id.values())
    for ti in meta.topics:
        path = normalize_path(ti.topic)
        if (path.startswith(TF_PREFIX + "/") and path not in linked_owner
                and path not in connected):
            errors.append(f"generated TF topic {path!r} is neither main-linked nor "
                          f"connected as a sub-TF — topic ignored")
    _check_subtf_conflicts(list(objects_by_id.values()), linked_owner, errors.append)


def _connected_paths(objects) -> set[str]:
    """All topic paths appearing in any object's topics-list connections."""
    out = set()
    for o in objects:
        conn = o.get("connections") or {}
        for paths in conn.get("topics", []):
            for p in paths:
                out.add(normalize_path(p))
    return out


def _check_subtf_conflicts(objects, linked_owner: dict, error_fn) -> None:
    """A generated TF connected via a topics list must not be any object's
    main TF (TFRef-linked): report the user error and drop the connection
    (the offending information is ignored, never corrected)."""
    for obj in objects:
        conn = obj.get("connections")
        if not conn:
            continue
        oid = obj.get("id", "?")
        new_topics = []
        changed = False
        for t, paths in zip(conn["t"], conn["topics"]):
            kept = []
            for p in paths:
                np = normalize_path(p)
                owner = linked_owner.get(np)
                if np.startswith(TF_PREFIX + "/") and owner is not None:
                    error_fn(f"object '{oid}' @ T+{float(t):.3f}s: TF '{np}' is the main TF "
                             f"of object '{owner}' — cannot be connected as a sub-TF; "
                             f"connection ignored")
                    changed = True
                    continue
                kept.append(p)
            new_topics.append(kept)
        if changed:
            conn["topics"] = new_topics


def _read_connections(reader, ts, connections, objects_by_id, declared, epoch_ns,
                      errors) -> None:
    """Parse the reserved /mviz/objects/<id>/topics TopicList subtopics."""
    for topic, conn in sorted(connections.items()):
        match = _CONNECTIONS_RE.match(topic)
        if not match:
            continue
        oid = match.group(1)
        obj = objects_by_id.get(oid)
        if obj is None:
            errors.append(f"{topic}: connections for unknown object {oid!r} — ignored")
            continue
        if denormalize_msgtype(conn.msgtype) != TOPIC_LIST_ROS_TYPE:
            errors.append(f"{topic}: expected {TOPIC_LIST_ROS_TYPE}, got "
                          f"{denormalize_msgtype(conn.msgtype)} — connection list ignored")
            continue
        ts_list, topics_list = [], []
        warned: set[str] = set()
        for _, ts_ns, raw in reader.messages(connections=[conn]):
            t = (ts_ns - epoch_ns) / 1e9
            try:
                m = ts.deserialize_ros1(raw, conn.msgtype)
            except SerdeError:
                errors.append(f"{topic} at T+{t:.3f}s: unreadable message ignored")
                continue
            paths = []
            for p in m.topics:
                p = normalize_path(p)
                if p not in declared:
                    if p not in warned:
                        warned.add(p)
                        errors.append(f"object {oid!r}: connected topic {p!r} is not in the "
                                      f"bag catalog — connection ignored")
                    continue
                paths.append(p)
            ts_list.append(t)
            topics_list.append(paths)
        if ts_list:
            obj["connections"] = {"t": ts_list, "topics": topics_list}


def _read_topic_series(reader, ts, conn, kind, path, epoch_ns, errors) -> dict:
    """Read one data topic's messages into its series columns."""
    t: list[float] = []
    if kind in ("scalar", "text"):
        cols = {"v": []}
    elif kind == "quaternion":
        cols = {"q": []}
    elif kind == "matrix":
        cols = {"v": [], "row_labels": [], "column_labels": []}
    elif kind == "ephemeris":
        cols = {k: [] for k in ("position", "velocity", "acceleration", "orientation",
                                "angular_velocity", "covariance", "frame", "time_system",
                                "center_body", "propagator", "object_id", "frame_id")}
    else:  # relative_state
        cols = {k: [] for k in ("position", "velocity", "orientation", "angular_velocity",
                                "covariance", "frame_type", "reference_id", "target_id",
                                "frame_id")}
    for _, ts_ns, raw in reader.messages(connections=[conn]):
        ti = (ts_ns - epoch_ns) / 1e9
        t.append(ti)
        try:
            m = ts.deserialize_ros1(raw, conn.msgtype)
        except SerdeError:
            t.pop()
            errors.append(f"{path} at bag time {ts_ns}: unreadable message ignored")
            continue
        if kind == "scalar":
            cols["v"].append(float(m.data))
        elif kind == "text":
            cols["v"].append(str(m.data))
        elif kind == "quaternion":
            cols["q"].append(_quat_list(m.quaternion))
        elif kind == "matrix":
            try:
                values, row_labels, column_labels = matrix_from_message(m)
            except ValueError as exc:
                t.pop()
                errors.append(f"{path} at T+{ti:.3f}s: {exc} — sample ignored")
                continue
            cols["v"].append(values)
            cols["row_labels"].append(row_labels)
            cols["column_labels"].append(column_labels)
        elif kind == "ephemeris":
            e = m
            cols["position"].append([float(e.position.x), float(e.position.y),
                                     float(e.position.z)])
            cols["velocity"].append([float(e.velocity.x), float(e.velocity.y),
                                     float(e.velocity.z)])
            cols["acceleration"].append([float(e.acceleration.x), float(e.acceleration.y),
                                         float(e.acceleration.z)])
            cols["orientation"].append(_quat_list(e.orientation))
            cols["angular_velocity"].append([float(v) for v in e.angular_velocity])
            cols["covariance"].append([float(v) for v in e.covariance])
            cols["frame"].append(int(e.frame))
            cols["time_system"].append(int(e.time_system))
            cols["center_body"].append(e.center_body)
            cols["propagator"].append(e.propagator)
            cols["object_id"].append(e.object_id)
            cols["frame_id"].append(e.header.frame_id)
        else:  # relative_state
            r = m
            cols["position"].append([float(v) for v in r.position])
            cols["velocity"].append([float(v) for v in r.velocity])
            cols["orientation"].append(_quat_list(r.orientation))
            cols["angular_velocity"].append([float(v) for v in r.angular_velocity])
            cols["covariance"].append([float(v) for v in r.covariance])
            cols["frame_type"].append(int(r.frame_type))
            cols["reference_id"].append(r.reference_id)
            cols["target_id"].append(r.target_id)
            cols["frame_id"].append(r.header.frame_id)
    series = {"t": t}
    if kind == "matrix":
        series["v"] = cols["v"]
        series["row_labels"] = _collapse(cols["row_labels"])
        series["column_labels"] = _collapse(cols["column_labels"])
    elif kind in ("ephemeris", "relative_state"):
        metadata = _EPHEMERIS_METADATA if kind == "ephemeris" else _RELATIVE_METADATA
        for name, values in cols.items():
            series[name] = _collapse(values) if name in metadata else values
    else:
        series.update(cols)
    return series


def _read_topics(reader, ts, connections, meta, epoch_ns, errors) -> tuple[list[dict], set]:
    """Build the topic dicts from the latched catalog, in catalog order."""
    topics = []
    declared: set[str] = set()
    for ti in meta.topics:
        path = normalize_path(ti.topic)
        declared.add(path)
        ros_type = _ros1_name(ti.ros_type)
        kind = KIND_FOR_ROS_TYPE.get(ros_type)
        if kind is None:
            errors.append(f"topic {path}: unknown ROS type {ti.ros_type!r} — topic ignored")
            continue
        conn = connections.get(path)
        if conn is None:
            series = {"t": []}  # declared in the catalog but no messages in the bag
        elif denormalize_msgtype(conn.msgtype) != ros_type:
            errors.append(f"topic {path}: catalog says {ros_type} but the stream carries "
                          f"{denormalize_msgtype(conn.msgtype)} — topic ignored")
            continue
        else:
            series = _read_topic_series(reader, ts, conn, kind, path, epoch_ns, errors)
        topics.append({"path": path, "name": ti.name, "type": kind,
                       "units": ti.units, "frame": ti.frame,
                       "t_start": float(ti.t_start), "t_end": float(ti.t_end),
                       "const": bool(ti.const), "interp": ti.interp,
                       "max_points": int(ti.max_points), "series": series})
        dark = _dark_pairs(ti)
        if dark:
            topics[-1]["dark"] = dark
        if path.startswith(TF_PREFIX + "/"):
            topics[-1]["generated"] = True
    return topics, declared


def _dark_pairs(ti) -> list[list[float]]:
    """TopicInfo.dark (flat float64[] pairs) -> [[t1, t2], ...]; [] when unset.

    Malformed flat lists (odd length, non-finite) are ignored defensively —
    generation-time validation (DarkRule) is what enforces well-formedness.
    """
    raw = getattr(ti, "dark", None)
    if raw is None:
        return []
    flat = [float(v) for v in raw]  # ndarray or list
    if len(flat) % 2:
        return []
    pairs = []
    for i in range(0, len(flat), 2):
        a, b = float(flat[i]), float(flat[i + 1])
        if not (math.isfinite(a) and math.isfinite(b)):
            return []
        pairs.append([a, b])
    return pairs

def read_bag(path, *, typestore=None) -> dict:
    """Read a MissionViz ROS1 .bag into the recording-dict shape write_bag() consumes.

    Returns {schema_version, name, epoch, duration_s, events, segments, topics,
    objects} — plus a "parse_errors" list of plain-text lines when user errors
    were found in the bag (the offending information is ignored, never
    corrected). Raises ValueError when the file is not a MissionViz recording.
    """
    path = Path(path)
    ts = typestore or get_typestore()
    errors: list[str] = []
    with Reader(str(path)) as reader:
        connections = {c.topic: c for c in reader.connections}
        meta_conn = connections.get(META_TOPIC)
        if meta_conn is None:
            raise ValueError(f"not a MissionViz bag (no {META_TOPIC}): {path}")
        # Format guard: the meta message definition must match this schema.
        _msgdef, md5 = ts.generate_msgdef(meta_conn.msgtype)
        if getattr(meta_conn, "digest", None) not in (None, md5):
            raise ValueError(
                f"unsupported recording format ({META_TOPIC} definition mismatch): {path}")
        try:
            raw = next(iter(reader.messages(connections=[meta_conn])))[2]
            meta = ts.deserialize_ros1(raw, meta_conn.msgtype)
        except (StopIteration, SerdeError) as exc:
            raise ValueError(f"cannot read {META_TOPIC}: {exc}") from exc
        objects_conn = connections.get(OBJECTS_TOPIC)
        if objects_conn is None:
            raise ValueError(f"not a MissionViz bag (no {OBJECTS_TOPIC} topic): {path}")
        # Format guard: the Object message definition must match this schema
        # (position moved out of snapshots into generated position topics).
        _objdef, obj_md5 = ts.generate_msgdef(objects_conn.msgtype)
        if getattr(objects_conn, "digest", None) not in (None, obj_md5):
            raise ValueError(
                f"unsupported recording format ({OBJECTS_TOPIC} definition mismatch): {path}")
        epoch_ns = epoch_to_ns(meta.epoch)
        events = _read_events(reader, ts, connections.get(EVENTS_TOPIC), errors)
        objects, objects_by_id = _read_objects(reader, ts, objects_conn, epoch_ns, errors)
        topics, declared = _read_topics(reader, ts, connections, meta, epoch_ns, errors)
        _read_connections(reader, ts, connections, objects_by_id, declared, epoch_ns, errors)
        _read_tf_refs(reader, ts, connections, objects_by_id, meta, epoch_ns, errors)
        # Object order: write_bag creates every object's /mviz/objects/<id>/tf
        # connection in recording-dict order (one TFRef record per object, an
        # empty address for abstract objects), and the bag header lists
        # connections in creation order — so header positions recover the
        # dict order exactly (the snapshot stream itself is timestamp-merged
        # on read, so first appearance there is NOT the write order). Bags
        # not written by write_bag may lack the /tf connection; those objects
        # fall back to first-appearance order, after the linked ones.
        header_pos = {c.topic: i for i, c in enumerate(reader.connections)}
        stream_pos = {o["id"]: i for i, o in enumerate(objects)}
        base = len(header_pos)
        objects.sort(key=lambda o: header_pos.get(tf_link_topic(o["id"]),
                                                  base + stream_pos[o["id"]]))
    rec = {"schema_version": "3.0-bag",
           "name": meta.name, "epoch": meta.epoch,
           "duration_s": float(meta.duration_s),
           "events": events,
           "segments": [{"name": s.name, "t_start": float(s.t_start),
                         "t_end": float(s.t_end)} for s in meta.segments],
           "topics": topics,
           "objects": objects}
    if errors:
        rec["parse_errors"] = errors
    return rec


EPHEMERIS_ROS_TYPE = "missionviz_msgs/EphemerisSample"
RELATIVE_STATE_ROS_TYPE = "missionviz_msgs/RelativeState"
OBJECT_ROS_TYPE = "missionviz_msgs/Object"
TRAJECTORY_ROS_TYPES = frozenset((EPHEMERIS_ROS_TYPE, RELATIVE_STATE_ROS_TYPE))

NUMERIC_COLUMNS = {
    "geometry_msgs/QuaternionStamped": ("t", "w", "x", "y", "z"),  # w-first on the wire
    "std_msgs/Float64": ("t", "v"),
    "std_msgs/String": ("t", "v"),  # String windows are plain JSON (encode.py)
    MATRIX_ROS_TYPE: ("t", "v", "row_labels", "column_labels"),  # ragged JSON columns
    EPHEMERIS_ROS_TYPE: (
        "t", "x", "y", "z", "vx", "vy", "vz", "ax", "ay", "az",
        "qw", "qx", "qy", "qz", "wx", "wy", "wz",
        *(f"cov{i}" for i in range(36)), "frame", "time_system",
    ),
    RELATIVE_STATE_ROS_TYPE: (
        "t", "px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz",
        *(f"cov{i}" for i in range(36)), "frame_type",
    ),
}
STRING_COLUMNS = {
    MATRIX_ROS_TYPE: ("v", "row_labels", "column_labels"),
    EPHEMERIS_ROS_TYPE: ("frame_id", "center_body", "propagator", "object_id"),
    RELATIVE_STATE_ROS_TYPE: ("frame_id", "reference_id", "target_id"),
}
COLUMNS = {
    ros_type: names + STRING_COLUMNS.get(ros_type, ())
    for ros_type, names in NUMERIC_COLUMNS.items()
}


# Marker types the globe renderer can draw (visualization_msgs/Marker.type)
SUPPORTED_MARKER_TYPES = frozenset((1, 2, 3, 10))  # CUBE, SPHERE, CYLINDER, MESH_RESOURCE

# Reserved namespace: data topics must not live under /mviz/ (metadata only),
# except the system-generated position topics under /mviz/tf/.
RESERVED_PREFIX = "/mviz/"


def _event_position(m) -> dict | None:
    """Catalog `position` dict for an Event message, or None when unlocated."""
    kind = int(getattr(m, "position_kind", 0) or 0)
    if kind == POSITION_EPHEMERIS:
        e = m.ephemeris
        q = e.orientation
        return {
            "type": "ephemeris",
            "position": [float(e.position.x), float(e.position.y), float(e.position.z)],
            "orientation": [float(q.w), float(q.x), float(q.y), float(q.z)],
            "frame": int(e.frame), "time_system": int(e.time_system),
            "center_body": e.center_body, "frame_id": e.header.frame_id,
        }
    if kind == POSITION_RELATIVE:
        r = m.relative
        q = r.orientation
        return {
            "type": "relative",
            "reference_id": r.reference_id, "target_id": r.target_id,
            "frame_type": int(r.frame_type),
            "position": [float(v) for v in r.position],
            "orientation": [float(q.w), float(q.x), float(q.y), float(q.z)],
        }
    return None


def _marker_dict(m) -> dict:
    """Catalog geometry dict for a visualization_msgs/Marker message."""
    q = m.pose.orientation
    return {
        "type": int(m.type),
        "type_name": MARKER_TYPE_NAMES.get(int(m.type), str(int(m.type))),
        "ns": m.ns, "id": int(m.id),
        "scale": [float(m.scale.x), float(m.scale.y), float(m.scale.z)],
        "color": [float(m.color.r), float(m.color.g), float(m.color.b), float(m.color.a)],
        "mesh_resource": m.mesh_resource,
        "text": m.text,
        "pose": {
            "position": [float(m.pose.position.x), float(m.pose.position.y), float(m.pose.position.z)],
            "orientation": [float(q.w), float(q.x), float(q.y), float(q.z)],
        },
    }


class BagReader:
    """One open .bag file = one recording instance (schema 3.0-bag).

    The shared lazy reader: catalog, events, objects (with lifecycle
    derivations and generated position topic links) and connections are read
    eagerly; topic series windows and raw message text are read on demand.
    This is the instance the MissionViz backend serves the frontend from.
    """

    def __init__(self, path, *, typestore=None):
        self.path = Path(path)
        self.ts = typestore or get_typestore()
        self.reader = Reader(self.path)
        self.reader.open()
        self.lock = threading.Lock()  # rosbags Reader is not thread-safe
        self.connections = {c.topic: c for c in self.reader.connections}
        self.parse_errors: list[str] = []
        meta_conn = self.connections.get(META_TOPIC)
        if meta_conn is None:
            self.close()
            raise ValueError(f"not a MissionViz bag (no {META_TOPIC}): {path}")
        # Format guard: the meta message definition must match this version.
        _msgdef, md5 = self.ts.generate_msgdef(meta_conn.msgtype)
        if getattr(meta_conn, "digest", None) not in (None, md5):
            self.close()
            raise ValueError(
                f"unsupported recording format ({META_TOPIC} definition mismatch): {path}")
        with self.lock:
            raw = next(iter(self.reader.messages(connections=[meta_conn])))[2]
        try:
            self._meta = self.ts.deserialize_ros1(raw, meta_conn.msgtype)
        except SerdeError as exc:
            self.close()
            raise ValueError(f"cannot read {META_TOPIC}: {exc}") from exc
        if OBJECTS_TOPIC not in self.connections:
            self.close()
            raise ValueError(f"not a MissionViz bag (no {OBJECTS_TOPIC} topic): {path}")
        # Format guard: the Object message definition must match this schema.
        objects_conn = self.connections[OBJECTS_TOPIC]
        _objdef, obj_md5 = self.ts.generate_msgdef(objects_conn.msgtype)
        if getattr(objects_conn, "digest", None) not in (None, obj_md5):
            self.close()
            raise ValueError(
                f"unsupported recording format ({OBJECTS_TOPIC} definition mismatch): {path}")
        self.epoch_ns = epoch_to_ns(self._meta.epoch)
        self.duration_s = float(self._meta.duration_s)
        self._bag_md5 = hashlib.md5(self.path.read_bytes()).hexdigest()
        self.events = self._read_events()
        self.objects = self._read_objects()
        self._sort_objects()
        self._read_connections()
        self._read_tf_refs()
        self._validate_parents()
        self.catalog = self._build_catalog()

    def _sort_objects(self) -> None:
        """Catalog object order = the recording-dict order: write_bag creates
        each object's /mviz/objects/<id>/tf connection in dict order (see
        read_bag). Objects without one (foreign bags) fall back to
        first-appearance order, after the linked ones."""
        header_pos = {c.topic: i for i, c in enumerate(self.reader.connections)}
        stream_pos = {o["id"]: i for i, o in enumerate(self.objects)}
        base = len(header_pos)
        self.objects.sort(key=lambda o: header_pos.get(tf_link_topic(o["id"]),
                                                       base + stream_pos[o["id"]]))

    def close(self) -> None:
        try:
            self.reader.close()
        except Exception:
            pass

    def _error(self, msg: str) -> None:
        """Report a user error found in the bag (plain text, Console tab)."""
        self.parse_errors.append(msg)

    # ---------------- reserved streams ----------------

    def _read_events(self) -> list[dict]:
        conn = self.connections.get(EVENTS_TOPIC)
        out = []
        if conn:
            with self.lock:
                msgs = list(self.reader.messages(connections=[conn]))
            for _, ts_ns, raw in msgs:
                try:
                    m = self.ts.deserialize_ros1(raw, conn.msgtype)
                except SerdeError:
                    self._error(f"event at bag time {ts_ns}: unreadable message ignored")
                    continue
                ev = {"t": float(m.t), "name": m.name, "kind": m.kind}
                if m.shape:
                    ev["shape"] = m.shape
                if m.color:
                    ev["color"] = m.color
                pos = _event_position(m)
                if pos is not None:
                    ev["position"] = pos
                out.append(ev)
        out.sort(key=lambda e: e["t"])
        return out

    def _read_objects(self) -> list[dict]:
        """Parse the /mviz/objects snapshot stream into object records.

        Position is NOT read from the snapshots (Object messages carry no
        position): it lives in the generated /mviz/tf/<id> topics,
        joined via the TFRef link records read in _read_tf_refs.
        Each object record:
        {id, label, parent, born, died, state, geometry, tf_refs, idle}.
        `idle` lists the [t1, t2] periods in which the object is alive but
        not drawn (STATE_IDLE snapshots); position topics keep emitting.
        """
        conn = self.connections.get(OBJECTS_TOPIC)
        objects: dict[str, dict] = {}
        order: list[str] = []
        if conn is None:
            return []
        if denormalize_msgtype(conn.msgtype) != OBJECT_ROS_TYPE:
            self._error(f"{OBJECTS_TOPIC}: expected {OBJECT_ROS_TYPE}, got "
                        f"{denormalize_msgtype(conn.msgtype)} — object stream ignored")
            return []
        with self.lock:
            msgs = list(self.reader.messages(connections=[conn]))
        for _, ts_ns, raw in msgs:
            t = (ts_ns - self.epoch_ns) / 1e9
            try:
                m = self.ts.deserialize_ros1(raw, conn.msgtype)
            except SerdeError:
                self._error(f"object snapshot at T+{t:.3f}s: unreadable message ignored")
                continue
            oid = m.id
            if not oid:
                self._error(f"object snapshot at T+{t:.3f}s: empty object id — snapshot ignored")
                continue
            state = int(m.state)
            if state not in (STATE_ACTIVE, STATE_DEACTIVATED, STATE_IDLE):
                self._error(f"object '{oid}' at T+{t:.3f}s: invalid state {state} — state ignored")
                state = None  # keep previous state
            obj = objects.get(oid)
            if obj is None:
                obj = objects[oid] = {
                    "id": oid, "label": "", "parent": "", "born": t, "died": None,
                    "state": 0, "geometry": None, "_last_state": 0,
                    "tf_refs": {"t": [], "topics": []},
                    "idle": [], "_idle_start": None,
                }
                order.append(oid)
            if m.label:
                obj["label"] = m.label
            if m.parent:
                obj["parent"] = m.parent
            if state is not None:
                if state == STATE_DEACTIVATED and obj["_last_state"] != STATE_DEACTIVATED:
                    obj["died"] = t
                elif state == STATE_ACTIVE and obj["_last_state"] == STATE_DEACTIVATED:
                    obj["died"] = None  # reactivated (IDLE does not clear death)
                # Idle periods: an IDLE snapshot starts one; the next
                # ACTIVE/DEACTIVATED snapshot ends it. Position topics keep
                # emitting throughout — only drawing stops.
                if state == STATE_IDLE:
                    # only while alive — an IDLE snapshot on a dead object
                    # changes nothing (reactivation requires ACTIVE)
                    if obj["_idle_start"] is None and obj["died"] is None:
                        obj["_idle_start"] = t
                elif obj["_idle_start"] is not None:
                    obj["idle"].append([obj["_idle_start"], t])
                    obj["_idle_start"] = None
                obj["_last_state"] = state
                obj["state"] = state
            if m.has_geometry:
                g = _marker_dict(m.geometry)
                if g["type"] not in SUPPORTED_MARKER_TYPES:
                    self._error(f"object '{oid}' at T+{t:.3f}s: unsupported geometry type "
                                f"{g['type']} ({g['type_name']}) — geometry ignored "
                                f"(supported: cube, sphere, cylinder, mesh)")
                else:
                    obj["geometry"] = g
        out = []
        for oid in order:
            obj = objects[oid]
            obj.pop("_last_state")
            if obj["_idle_start"] is not None:
                # still idle at the end of the recording (alive — a death
                # would have closed the period in the loop above): the
                # object stays not-drawn until the recording ends
                obj["idle"].append([obj["_idle_start"], self.duration_s])
            obj.pop("_idle_start")
            if obj["state"] == STATE_ACTIVE:
                obj["died"] = None
            obj["topics"] = []  # filled by _read_connections
            obj["connections"] = {"t": [], "topics": []}
            out.append(obj)
        return out

    def _read_tf_refs(self) -> None:
        """Parse the reserved /mviz/objects/<id>/tf TFRef link
        records and derive each object's abstract flag + position segments."""
        declared = {normalize_path(ti.topic): ti for ti in self._meta.topics}
        by_id = {o["id"]: o for o in self.objects}
        for topic, conn in sorted(self.connections.items()):
            match = _TF_LINK_RE.match(topic)
            if not match:
                continue
            oid = match.group(1)
            obj = by_id.get(oid)
            if obj is None:
                self._error(f"{topic}: TF links for unknown object '{oid}' — ignored")
                continue
            if denormalize_msgtype(conn.msgtype) != TF_REF_ROS_TYPE:
                self._error(f"{topic}: expected {TF_REF_ROS_TYPE}, got "
                            f"{denormalize_msgtype(conn.msgtype)} — TF links ignored")
                continue
            with self.lock:
                msgs = list(self.reader.messages(connections=[conn]))
            ts_list, addrs = [], []
            for _, ts_ns, raw in msgs:
                t = (ts_ns - self.epoch_ns) / 1e9
                try:
                    m = self.ts.deserialize_ros1(raw, conn.msgtype)
                except SerdeError:
                    self._error(f"{topic} at T+{t:.3f}s: unreadable message ignored")
                    continue
                addr = normalize_path(m.topic) if m.topic else ""
                if addr:
                    ti = declared.get(addr)
                    if ti is None:
                        self._error(f"object '{oid}' at T+{t:.3f}s: TF link points at "
                                    f"undeclared topic '{addr}' — link ignored")
                        continue
                    kind = KIND_FOR_ROS_TYPE.get(_ros1_name(ti.ros_type))
                    if kind not in ("ephemeris", "relative_state"):
                        self._error(f"object '{oid}' at T+{t:.3f}s: TF link points at "
                                    f"'{addr}' ({kind} topic) — not a position topic, link ignored")
                        continue
                if ts_list and t < ts_list[-1]:
                    self._error(f"object '{oid}' at T+{t:.3f}s: TF link times must be "
                                f"non-decreasing — record ignored")
                    continue
                if ts_list and addr == addrs[-1]:
                    self._error(f"object '{oid}' at T+{t:.3f}s: re-records an identical position "
                                f"link — record ignored")
                    continue
                ts_list.append(t)
                addrs.append(addr)
            if ts_list:
                obj["tf_refs"] = {"t": ts_list, "topics": addrs}
        for obj in self.objects:
            refs = obj["tf_refs"]
            obj["abstract"] = not any(addr for addr in refs["topics"])
            if obj["geometry"] is not None and obj["abstract"]:
                self._error(f"object '{obj['id']}': has geometry but no position (abstract objects "
                            f"are not drawn on the map)")
            obj["tf_segments"] = self._derive_tf_segments(obj)
            first = obj["tf_segments"][0] if obj["tf_segments"] else None
            obj["tf_topic"] = first["topic"] if first else None
            obj["tf_type"] = first["kind"] if first else None
            obj["tf_t_start"] = first["t0"] if first else None
            obj["tf_t_end"] = first["t1"] if first else None
        # generated TF topics must be either main-linked (TFRef) or connected
        # as sub-TFs (TopicList); anything else is a user error, reported and
        # ignored. A sub-TF connection to another object's main TF is also an
        # error (each TF has exactly one owner object).
        linked_owner: dict[str, str] = {}
        for obj in self.objects:
            for addr in obj["tf_refs"]["topics"]:
                if addr:
                    linked_owner[addr] = obj["id"]
        connected = _connected_paths(self.objects)
        for ti in self._meta.topics:
            path = normalize_path(ti.topic)
            if path.startswith(TF_PREFIX + "/") and path not in linked_owner and path not in connected:
                self._error(f"generated TF topic {path!r} is neither main-linked nor "
                            f"connected as a sub-TF — topic ignored")
        _check_subtf_conflicts(self.objects, linked_owner, self._error)

    def _first_message_metadata(self, path: str) -> dict:
        """Kind-specific metadata from the FIRST message of a generated
        position topic (frame / reference identity for the catalog)."""
        if not hasattr(self, "_first_msg_meta"):
            self._first_msg_meta = {}
        if path in self._first_msg_meta:
            return self._first_msg_meta[path]
        out = {}
        conn = self.connections.get(path)
        if conn is not None:
            with self.lock:
                raw = next(iter(self.reader.messages(connections=[conn])), None)
            if raw is not None:
                _c, _ts_ns, data = raw
                try:
                    m = self.ts.deserialize_ros1(data, conn.msgtype)
                    ros_type = denormalize_msgtype(conn.msgtype)
                    if ros_type == EPHEMERIS_ROS_TYPE:
                        out = {"frame": int(m.frame), "frame_id": m.header.frame_id}
                    elif ros_type == RELATIVE_STATE_ROS_TYPE:
                        out = {"reference_id": m.reference_id, "target_id": m.target_id,
                               "frame_id": m.header.frame_id, "frame_type": int(m.frame_type)}
                except SerdeError:
                    pass
        self._first_msg_meta[path] = out
        return out

    def _derive_tf_segments(self, obj: dict) -> list[dict]:
        """Catalog tf_segments[] for an object, derived from its link
        records + the linked generated topics' TopicInfo (windows) and first
        messages (frame / reference identity)."""
        meta_by_path = {normalize_path(ti.topic): ti for ti in self._meta.topics}
        segs = []
        refs = obj["tf_refs"]
        for i, addr in enumerate(refs["topics"]):
            if not addr:
                continue
            ti = meta_by_path.get(addr)
            if ti is None:
                continue  # already reported in _read_tf_refs
            kind = KIND_FOR_ROS_TYPE.get(_ros1_name(ti.ros_type), "scalar")
            extra = self._first_message_metadata(addr)
            if kind == "relative_state":
                label = ("main tf" if not segs else
                         f"main tf · relative to {extra.get('reference_id', '')}")
                seg = {"t0": float(ti.t_start), "t1": float(ti.t_end),
                       "kind": "relative_state", "topic": addr, "label": label,
                       "reference_id": extra.get("reference_id", ""),
                       "target_id": extra.get("target_id", ""),
                       "frame_id": extra.get("frame_id", ""),
                       "frame_type": extra.get("frame_type", 1)}
            else:
                label = "main tf" if not segs else f"main tf #{len(segs) + 1}"
                seg = {"t0": float(ti.t_start), "t1": float(ti.t_end),
                       "kind": "ephemeris", "topic": addr, "label": label,
                       "frame": extra.get("frame", 1),
                       "frame_id": extra.get("frame_id", "")}
            segs.append(seg)
        return segs

    def _read_connections(self) -> None:
        """Parse the reserved /mviz/objects/<id>/topics TopicList subtopics."""
        by_id = {o["id"]: o for o in self.objects}
        declared = {t.topic for t in self._meta.topics}
        for topic, conn in sorted(self.connections.items()):
            match = _CONNECTIONS_RE.match(topic)
            if not match:
                continue
            oid = match.group(1)
            if denormalize_msgtype(conn.msgtype) != TOPIC_LIST_ROS_TYPE:
                self._error(f"{topic}: expected {TOPIC_LIST_ROS_TYPE}, got "
                            f"{denormalize_msgtype(conn.msgtype)} — connection list ignored")
                continue
            obj = by_id.get(oid)
            if obj is None:
                self._error(f"{topic}: connections for unknown object '{oid}' — ignored")
                continue
            with self.lock:
                msgs = list(self.reader.messages(connections=[conn]))
            warned: set[str] = set()
            for _, ts_ns, raw in msgs:
                t = (ts_ns - self.epoch_ns) / 1e9
                try:
                    m = self.ts.deserialize_ros1(raw, conn.msgtype)
                except SerdeError:
                    self._error(f"{topic} at T+{t:.3f}s: unreadable message ignored")
                    continue
                paths = []
                for p in m.topics:
                    if p not in declared:
                        if p not in warned:
                            warned.add(p)
                            self._error(f"object '{oid}': connected topic '{p}' is not in the "
                                        f"bag catalog — connection ignored")
                        continue
                    paths.append(p)
                obj["connections"]["t"].append(t)
                obj["connections"]["topics"].append(paths)
        # union of connected paths per object, in catalog order
        catalog_order = [t.topic for t in self._meta.topics]
        for obj in self.objects:
            connected = {p for paths in obj["connections"]["topics"] for p in paths}
            obj["topics"] = [p for p in catalog_order if p in connected]

    def _validate_parents(self) -> None:
        """Object-tree validation: unknown parents and cycles are reported and
        the offending parent link is ignored (never corrected silently)."""
        ids = {o["id"] for o in self.objects}
        for obj in self.objects:
            if obj["parent"] and obj["parent"] not in ids:
                self._error(f"object '{obj['id']}': unknown parent '{obj['parent']}' — "
                            f"parent link ignored (treated as root)")
                obj["parent"] = ""
        parent = {o["id"]: o["parent"] for o in self.objects}
        by_id = {o["id"]: o for o in self.objects}
        for oid in sorted(parent):
            path = [oid]
            cur = oid
            while parent.get(cur):
                nxt = parent[cur]
                if nxt in path:
                    self._error(f"object '{cur}': parent cycle via '{nxt}' — "
                                f"parent link of '{cur}' ignored")
                    parent[cur] = ""
                    by_id[cur]["parent"] = ""
                    break
                path.append(nxt)
                cur = nxt

    # ---------------- catalog (rostopic list/info) ----------------

    def _build_catalog(self) -> dict:
        meta = self._meta
        bag_topics = set(self.connections)
        # main TFs (TFRef-linked) vs sub-TFs (topics-list connections only)
        main_linked = {a for o in self.objects
                       for a in (o.get("tf_refs") or {}).get("topics", []) if a}
        connected_all = _connected_paths(self.objects)
        catalog_order = [ti.topic for ti in meta.topics]
        topics = []
        for ti in meta.topics:
            path = ti.topic
            if path.startswith(RESERVED_PREFIX) and not path.startswith(TF_PREFIX + "/"):
                self._error(f"topic '{path}': data topics must not live under the reserved "
                            f"{RESERVED_PREFIX}* namespace — topic ignored")
                continue
            if path not in bag_topics:
                self._error(f"topic '{path}': declared in /mviz/meta but no messages in the "
                            f"bag — topic ignored")
                continue
            kind = KIND_FOR_ROS_TYPE.get(ti.ros_type, "scalar")
            units = ti.units
            topics.append({
                "path": path, "name": ti.name or path, "type": kind, "ros_type": ti.ros_type,
                "units": units, "frame": ti.frame,
                "t_start": float(ti.t_start), "t_end": float(ti.t_end),
                "const": bool(ti.const), "interp": ti.interp,
                "max_points": int(ti.max_points),
            })
            dark = _dark_pairs(ti)
            if dark:
                topics[-1]["dark"] = dark
            if path.startswith(TF_PREFIX + "/"):
                topics[-1]["generated"] = True
                if path in main_linked:
                    topics[-1]["tf"] = "main"
                elif path in connected_all:
                    topics[-1]["tf"] = "sub"
        declared = {t["path"] for t in topics}
        for path, conn in sorted(self.connections.items()):
            if (path in (META_TOPIC, EVENTS_TOPIC, OBJECTS_TOPIC)
                    or _CONNECTIONS_RE.match(path) or _TF_LINK_RE.match(path)):
                continue  # reserved metadata streams, not data topics
            if path not in declared and not path.startswith(RESERVED_PREFIX):
                self._error(f"topic '{path}': present in the bag but not declared in "
                            f"/mviz/meta — topic ignored")
        objects = []
        for obj in self.objects:
            # union of connected paths per object, in catalog order, computed
            # from the (conflict-cleaned) connection records
            connected = {p for paths in (obj.get("connections") or {}).get("topics", [])
                         for p in paths}
            obj_topics = [p for p in catalog_order if p in connected]
            sub_tfs = []
            for p in obj_topics:
                if p.startswith(TF_PREFIX + "/") and p not in main_linked:
                    name = re.sub(r"/\d+$", "", p[len(TF_PREFIX) + 1:])
                    sub_tfs.append({"path": p, "name": name})
            objects.append({
                "id": obj["id"], "label": obj["label"] or obj["id"],
                "parent": obj["parent"] or None,
                "born": float(obj["born"]),
                "died": float(obj["died"]) if obj["died"] is not None else None,
                "state": ("deactivated" if obj["died"] is not None
                          else "idle" if obj["state"] == STATE_IDLE else "active"),
                "abstract": bool(obj["abstract"]),
                "tf_type": obj["tf_type"],
                "tf_topic": obj["tf_topic"],
                "tf_t_start": obj["tf_t_start"],
                "tf_t_end": obj["tf_t_end"],
                "tf_segments": obj.get("tf_segments", []),
                "tf_refs": obj.get("tf_refs", {"t": [], "topics": []}),
                "geometry": obj["geometry"],
                "topics": obj_topics,
                "connections": obj["connections"],
            })
            if sub_tfs:
                objects[-1]["sub_tfs"] = sub_tfs
            if obj.get("idle"):
                objects[-1]["idle"] = [[float(a), float(b)] for a, b in obj["idle"]]
        return {
            "schema_version": "3.0-bag",
            "name": meta.name, "epoch": meta.epoch, "duration_s": self.duration_s,
            "events": self.events,
            "segments": [{"name": s.name, "t_start": float(s.t_start), "t_end": float(s.t_end)}
                         for s in meta.segments],
            "topics": topics,
            "objects": objects,
            "parse_errors": list(self.parse_errors),
        }

    def meta(self) -> dict:
        return {
            "name": self.catalog["name"],
            "epoch": self.catalog["epoch"],
            "duration_s": self.duration_s,
            "bag": self.path.name,
            "n_objects": len(self.catalog["objects"]),
            "n_topics": len(self.catalog["topics"]),
            "n_events": len(self.events),
            "n_errors": len(self.parse_errors),
        }

    def topic_counts(self) -> dict:
        """Per-topic message counts from the bag index (no message parsing)."""
        with self.lock:
            return {topic: info.msgcount for topic, info in self.reader.topics.items()}

    def diff(self, other: "BagRecording") -> dict:
        """Diff against another BagRecording (typically the previous revision):
        which topics / objects were added/removed and which topics' time ranges
        or message counts changed."""
        old_t = {t["path"]: t for t in self.catalog["topics"]}
        new_t = {t["path"]: t for t in other.catalog["topics"]}
        old_o = {o["id"]: o for o in self.catalog["objects"]}
        new_o = {o["id"]: o for o in other.catalog["objects"]}
        old_c = self.topic_counts()
        new_c = other.topic_counts()
        changed = []
        for path in sorted(set(old_t) & set(new_t)):
            a, b = old_t[path], new_t[path]
            co, cn = old_c.get(path, 0), new_c.get(path, 0)
            if ((a["t_start"], a["t_end"], co) != (b["t_start"], b["t_end"], cn)
                    or a["ros_type"] != b["ros_type"] or a["type"] != b["type"]):
                change = {"topic": path, "t0": [a["t_start"], b["t_start"]],
                          "t1": [a["t_end"], b["t_end"]], "count": [co, cn]}
                if a["ros_type"] != b["ros_type"] or a["type"] != b["type"]:
                    change["ros_type"] = [a["ros_type"], b["ros_type"]]
                    change["kind"] = [a["type"], b["type"]]
                changed.append(change)
        def _pos_sig(o):
            return tuple((s.get("kind"), s.get("reference_id"), s.get("t0"), s.get("t1"))
                         for s in o.get("tf_segments", []))
        changed_objects = [
            {"object": oid,
             "born": [old_o[oid]["born"], new_o[oid]["born"]],
             "died": [old_o[oid]["died"], new_o[oid]["died"]]}
            for oid in sorted(set(old_o) & set(new_o))
            if (old_o[oid]["born"], old_o[oid]["died"], old_o[oid]["parent"], _pos_sig(old_o[oid]))
            != (new_o[oid]["born"], new_o[oid]["died"], new_o[oid]["parent"], _pos_sig(new_o[oid]))
        ]
        return {
            "changed": bool(set(old_t) != set(new_t) or changed or changed_objects
                            or set(old_o) != set(new_o)
                            or self.duration_s != other.duration_s
                            or self.catalog["schema_version"] != other.catalog["schema_version"]),
            "added_topics": sorted(set(new_t) - set(old_t)),
            "removed_topics": sorted(set(old_t) - set(new_t)),
            "changed_topics": changed,
            "added_objects": sorted(set(new_o) - set(old_o)),
            "removed_objects": sorted(set(old_o) - set(new_o)),
            "changed_objects": changed_objects,
            "duration_s": [self.duration_s, other.duration_s],
            "schema_version": [self.catalog["schema_version"], other.catalog["schema_version"]],
            "n_events": [len(self.events), len(other.events)],
            "n_errors": [len(self.parse_errors), len(other.parse_errors)],
            "bag": other.path.name,
            "bag_md5": other._bag_md5,
        }

    # ---------------- windowed series (rostopic echo) ----------------

    def read_window(self, topic: str, t0: float, t1: float, max_points: int) -> dict:
        """Read one topic in [t0, t1] (s since epoch), decimated to max_points.

        Returns {"ros_type", "count", "columns": {name: np.ndarray | list}}.
        Numeric columns are ndarrays; new-type string columns are lists.  The
        same stride indices are applied to both. Raises KeyError for unknown
        topics. Generated position topics (/mviz/tf/<id>[/n]) are
        ordinary stored topics and are served like any other.
        """
        with self.lock:
            conn = self.connections.get(topic)
            if conn is None:
                raise KeyError(topic)
            ros_type = denormalize_msgtype(conn.msgtype)
            if ros_type not in COLUMNS:
                raise KeyError(f"unsupported message type {ros_type} on {topic}")
            start = self.epoch_ns + int(t0 * 1e9)
            stop = self.epoch_ns + int(t1 * 1e9) + 1
            names = COLUMNS[ros_type]
            cols = {n: [] for n in names}
            for _, ts_ns, raw in self.reader.messages(connections=[conn], start=start, stop=stop):
                m = self.ts.deserialize_ros1(raw, conn.msgtype)
                t = (ts_ns - self.epoch_ns) / 1e9
                if ros_type == "geometry_msgs/QuaternionStamped":
                    q = m.quaternion  # ROS order (x,y,z,w) -> wire order (w,x,y,z)
                    cols["t"].append(t)
                    cols["w"].append(q.w)
                    cols["x"].append(q.x)
                    cols["y"].append(q.y)
                    cols["z"].append(q.z)
                elif ros_type == "std_msgs/Float64":
                    cols["t"].append(t)
                    cols["v"].append(m.data)
                elif ros_type == EPHEMERIS_ROS_TYPE:
                    cols["t"].append(t)
                    for name, value in zip(("x", "y", "z"), (m.position.x, m.position.y, m.position.z)):
                        cols[name].append(value)
                    for name, value in zip(("vx", "vy", "vz"), (m.velocity.x, m.velocity.y, m.velocity.z)):
                        cols[name].append(value)
                    for name, value in zip(("ax", "ay", "az"), (m.acceleration.x, m.acceleration.y, m.acceleration.z)):
                        cols[name].append(value)
                    q = m.orientation  # ROS order (x,y,z,w) -> wire order (w,x,y,z)
                    for name, value in zip(("qw", "qx", "qy", "qz"), (q.w, q.x, q.y, q.z)):
                        cols[name].append(value)
                    for name, value in zip(("wx", "wy", "wz"), m.angular_velocity):
                        cols[name].append(value)
                    for i, value in enumerate(m.covariance):
                        cols[f"cov{i}"].append(value)
                    cols["frame"].append(m.frame)
                    cols["time_system"].append(m.time_system)
                    cols["frame_id"].append(m.header.frame_id)
                    cols["center_body"].append(m.center_body)
                    cols["propagator"].append(m.propagator)
                    cols["object_id"].append(m.object_id)
                elif ros_type == RELATIVE_STATE_ROS_TYPE:
                    cols["t"].append(t)
                    for name, value in zip(("px", "py", "pz"), m.position):
                        cols[name].append(value)
                    for name, value in zip(("vx", "vy", "vz"), m.velocity):
                        cols[name].append(value)
                    q = m.orientation  # ROS order (x,y,z,w) -> wire order (w,x,y,z)
                    for name, value in zip(("qw", "qx", "qy", "qz"), (q.w, q.x, q.y, q.z)):
                        cols[name].append(value)
                    for name, value in zip(("wx", "wy", "wz"), m.angular_velocity):
                        cols[name].append(value)
                    for i, value in enumerate(m.covariance):
                        cols[f"cov{i}"].append(value)
                    cols["frame_type"].append(m.frame_type)
                    cols["frame_id"].append(m.header.frame_id)
                    cols["reference_id"].append(m.reference_id)
                    cols["target_id"].append(m.target_id)
                elif ros_type == MATRIX_ROS_TYPE:
                    values, row_labels, column_labels = matrix_from_message(m)
                    cols["t"].append(t)
                    cols["v"].append(values)
                    cols["row_labels"].append(row_labels)
                    cols["column_labels"].append(column_labels)
                else:  # std_msgs/String
                    cols["t"].append(t)
                    cols["v"].append(m.data)
        n = len(cols["t"])
        idx = np.arange(n)
        if max_points and n > max_points:
            idx = np.linspace(0, n - 1, max_points).astype(int)
        out = {}
        string_names = STRING_COLUMNS.get(ros_type, ())
        for k, v in cols.items():
            if ros_type == "std_msgs/String" or k in string_names:
                out[k] = [v[i] for i in idx]
            else:
                out[k] = np.asarray(v, dtype=float)[idx]
        return {"ros_type": ros_type, "count": n, "columns": out}

    # ---------------- full ROS message text (raw inspectors) ----------------

    @staticmethod
    def _format_base(value, base_type: str) -> str:
        if isinstance(value, np.generic):
            value = value.item()
        if base_type == "string":
            return json.dumps(str(value), ensure_ascii=False)
        if base_type == "bool":
            return "true" if bool(value) else "false"
        if base_type in ("float32", "float64"):
            return repr(float(value))
        if base_type in ("byte", "char"):
            return str(int(value))
        return str(value)

    def _message_lines(self, message, msgtype: str, indent: int = 0) -> list[str]:
        """Return deterministic rostopic-echo-like YAML text for one message."""
        lines = []
        for name, spec in self.ts.fielddefs[msgtype][1]:
            nodetype, arg = spec
            value = getattr(message, name)
            prefix = " " * indent + f"{name}:"
            if nodetype == Nodetype.NAME:
                lines.append(prefix)
                lines.extend(self._message_lines(value, arg, indent + 2))
                continue
            if nodetype in (Nodetype.ARRAY, Nodetype.SEQUENCE):
                (subtype, subarg), _count = arg
                values = list(value)
                if subtype == Nodetype.BASE:
                    rendered = ", ".join(self._format_base(v, subarg[0]) for v in values)
                    lines.append(f"{prefix} [{rendered}]")
                elif not values:
                    lines.append(f"{prefix} []")
                else:
                    lines.append(prefix)
                    for item in values:
                        lines.append(" " * (indent + 2) + "-")
                        lines.extend(self._message_lines(item, subarg, indent + 4))
                continue
            lines.append(f"{prefix} {self._format_base(value, arg[0])}")
        return lines

    def _sample_text(self, topic: str, ros_type: str, msgtype: str, t: float, ts_ns: int, message) -> str:
        header = [
            f"# topic: {topic}",
            f"# ros_type: {ros_type}",
            f"# t: {t:.9f} s",
            f"# bag_timestamp_ns: {ts_ns}",
        ]
        return "\n".join(header + self._message_lines(message, msgtype, 0))

    def _raw_messages(self, topic: str, t: float | None = None) -> tuple[str, str, list]:
        with self.lock:
            conn = self.connections.get(topic)
            if conn is None:
                raise KeyError(topic)
            msgtype = conn.msgtype
            ros_type = denormalize_msgtype(msgtype)
            if t is None:
                raw_messages = list(self.reader.messages(connections=[conn]))
            else:
                # A narrow index window avoids decoding an entire high-rate topic
                # for a single timeline dot. The final exact check is in seconds.
                start = self.epoch_ns + int((float(t) - 1e-6) * 1e9)
                stop = self.epoch_ns + int((float(t) + 1e-6) * 1e9) + 1
                raw_messages = list(self.reader.messages(connections=[conn], start=start, stop=stop))
        return ros_type, msgtype, raw_messages

    def read_topic_text(self, topic: str) -> dict:
        """Return every undecimated message on a topic as deterministic text."""
        ros_type, msgtype, raw_messages = self._raw_messages(topic)
        samples = []
        for _connection, ts_ns, raw in raw_messages:
            message = self.ts.deserialize_ros1(raw, msgtype)
            t = (ts_ns - self.epoch_ns) / 1e9
            samples.append(self._sample_text(topic, ros_type, msgtype, t, ts_ns, message))
        return {
            "topic": topic,
            "ros_type": ros_type,
            "count": len(samples),
            "text": "\n---\n".join(samples),
        }

    def read_topic_message(self, topic: str, t: float) -> dict:
        """Return the complete message whose bag timestamp matches ``t``."""
        requested = float(t)
        ros_type, msgtype, raw_messages = self._raw_messages(topic, requested)
        candidates = []
        for _connection, ts_ns, raw in raw_messages:
            actual = (ts_ns - self.epoch_ns) / 1e9
            if abs(actual - requested) <= 1.1e-6:
                candidates.append((abs(actual - requested), actual, ts_ns, raw))
        if not candidates:
            raise KeyError(f"no message on {topic} at T+{requested:.9f}s")
        _distance, actual, ts_ns, raw = min(candidates, key=lambda item: item[0])
        message = self.ts.deserialize_ros1(raw, msgtype)
        return {
            "topic": topic,
            "ros_type": ros_type,
            "t": actual,
            "text": self._sample_text(topic, ros_type, msgtype, actual, ts_ns, message),
        }

    def etag(self, key) -> str:
        return f"{self._bag_md5}-{key}"
