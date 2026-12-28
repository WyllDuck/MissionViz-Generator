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
"""

import json
import re
from pathlib import Path

from rosbags.rosbag1 import Reader
from rosbags.serde import SerdeError
from rosbags.typesys.msg import normalize_msgtype, denormalize_msgtype

from missionviz_msgs.bagio import (KIND_FOR_ROS_TYPE, META_TOPIC, EVENTS_TOPIC,
                                   OBJECTS_TOPIC, MARKER_TYPE_NAMES, STATE_ACTIVE,
                                   STATE_DEACTIVATED, POSITION_NONE, POSITION_EPHEMERIS,
                                   POSITION_RELATIVE, connections_topic, normalize_path)
from missionviz_msgs.matrix import matrix_from_message
from missionviz_msgs.types import get_typestore, epoch_to_ns

__all__ = ["read_bag"]

TOPIC_LIST_ROS_TYPE = "missionviz_msgs/TopicList"
_CONNECTIONS_RE = re.compile("^" + re.escape(OBJECTS_TOPIC) + r"/([^/]+)/topics$")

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
    """Recording-dict position from an Object/Event message (None if none)."""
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
        ev = {"t": float(m.t), "name": m.name, "kind": m.kind, "payload": {}}
        if m.payload_json:
            try:
                ev["payload"] = json.loads(m.payload_json)
            except json.JSONDecodeError:
                errors.append(f"event {m.name!r}: invalid payload_json ignored")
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
        if state not in (STATE_ACTIVE, STATE_DEACTIVATED):
            errors.append(f"object {oid!r} at T+{t:.3f}s: invalid state {state} — "
                          f"previous state kept")
            state = obj["_last_state"]
        obj["_last_state"] = state
        pkind = int(m.position_kind)
        if pkind not in (POSITION_NONE, POSITION_EPHEMERIS, POSITION_RELATIVE):
            errors.append(f"object {oid!r} at T+{t:.3f}s: invalid position_kind {pkind} — "
                          f"position ignored")
            pkind = POSITION_NONE
        sample = {"t": t, "state": state, "position": None, "geometry": None}
        if pkind != POSITION_NONE:
            sample["position"] = _position_dict(m)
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
    return topics, declared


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
            raise ValueError(f"not a MissionViz recording (no {META_TOPIC}): {path}")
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
            raise ValueError(f"not a MissionViz recording (no {OBJECTS_TOPIC} topic): {path}")
        epoch_ns = epoch_to_ns(meta.epoch)
        events = _read_events(reader, ts, connections.get(EVENTS_TOPIC), errors)
        objects, objects_by_id = _read_objects(reader, ts, objects_conn, epoch_ns, errors)
        topics, declared = _read_topics(reader, ts, connections, meta, epoch_ns, errors)
        _read_connections(reader, ts, connections, objects_by_id, declared, epoch_ns, errors)
        # Object order: the bag index lists connection records in creation
        # order, which for bags written by write_bag is the recording dict's
        # object order (the snapshot stream itself is timestamp-merged on
        # read, so first appearance there is NOT the write order). Objects
        # without a /topics connection record (no TopicList messages) fall
        # back to their first-appearance order, after the connected ones.
        header_pos = {c.topic: i for i, c in enumerate(reader.connections)}
        stream_pos = {o["id"]: i for i, o in enumerate(objects)}
        base = len(header_pos)
        objects.sort(key=lambda o: header_pos.get(connections_topic(o["id"]),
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
