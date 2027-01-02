# 6 · Message reference

A MissionViz recording (`.bag`) is built from **eight `missionviz_msgs`
messages** plus a few standard ROS messages for data topics. This page is the
field-by-field reference: for each message — where it is published, every
parameter with its type, units and meaning, and one concrete example
definition. The `.msg` sources are linked; the Python classes that produce
these messages are documented in
[Generating with the module](08-generating-with-the-module.md), and the topic
layout in [Anatomy of a recording](01-anatomy-of-a-recording.md).

Conventions that apply to every message:

- **Time** — `header.stamp` carries the absolute time (recording epoch + t);
  plain `t` fields are seconds since `RecordingMeta.epoch`.
- **Quaternions** — module/wire rows are `[w, x, y, z]`; the ROS
  `geometry_msgs/Quaternion` field itself is `(x, y, z, w)`. Identity is `w=1`.
- **`std_msgs/Header`** — `seq` (uint32), `stamp` (time), `frame_id` (string,
  e.g. `ecef`, `vehicle_body`).
- **Examples** below use the *recording-dict* shape — the format
  `write_bag()` consumes and `read_bag()` produces (see
  [Generating with the module](08-generating-with-the-module.md)). The model
  class equivalent is named next to each example.

## `RecordingMeta` — the latched catalog

Published **latched** on `/mviz/meta` — one message per recording. Source:
[`missionviz_msgs/msg/RecordingMeta.msg`](../missionviz_msgs/msg/RecordingMeta.msg).

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | message header; `stamp` = recording epoch |
| `name` | `string` | — | recording name, e.g. `invented-ascent-multipart` |
| `epoch` | `string` | ISO-8601 UTC | recording epoch, e.g. `2026-01-01T00:00:00Z` — all `t` values are seconds since this instant |
| `duration_s` | `float64` | s | recording duration |
| `segments` | `missionviz_msgs/Segment[]` | — | named mission phases (may overlap) |
| `topics` | `missionviz_msgs/TopicInfo[]` | — | the **flat** topic catalog — one entry per data topic; objects are NOT declared here |

Example:

```python
{
    "name": "my-launch", "epoch": "2026-03-01T14:00:00Z", "duration_s": 600.0,
    "segments": [{"name": "Ascent", "t_start": 0.0, "t_end": 152.0}],
    "topics": [ ... one TopicInfo entry per data topic ... ],
}
```

Model class: `Recording("my-launch", "2026-03-01T14:00:00Z", 600.0)` — the
message is assembled by `generate()` from the segments and topics you add.

## `Segment` — named mission phase

Carried inside `RecordingMeta.segments[]`. Source:
[`missionviz_msgs/msg/Segment.msg`](../missionviz_msgs/msg/Segment.msg).

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `name` | `string` | — | phase name, e.g. `Ascent` |
| `t_start` | `float64` | s since epoch | phase start |
| `t_end` | `float64` | s since epoch | phase end — segments may overlap; the app packs them into timeline lanes |

Example: `{"name": "Ascent", "t_start": 0.0, "t_end": 152.0}` — model class
`Segment("Ascent", 0.0, 152.0)`.

## `TopicInfo` — one catalog entry per data topic

Carried inside `RecordingMeta.topics[]` (latched). Source:
[`missionviz_msgs/msg/TopicInfo.msg`](../missionviz_msgs/msg/TopicInfo.msg).

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `topic` | `string` | — | full topic path, e.g. `/telecom/link_quality` — the path does **not** assign object ownership |
| `name` | `string` | — | display name, e.g. `link_quality` |
| `ros_type` | `string` | — | ROS1 message type, e.g. `std_msgs/Float64` (kind → type table below) |
| `units` | `string` | — | `""` or unit(s); multi-column series join with commas, e.g. `m,m/s,m/s^2` |
| `frame` | `string` | — | `""`, `ECEF`, `body`, `vehicle_body`, … |
| `t_start` | `float64` | s since epoch | series start |
| `t_end` | `float64` | s since epoch | series end |
| `const` | `bool` | — | constant topic: single sample, zebra row in the UI |
| `max_points` | `int32` | samples | server-side decimation cap for this topic (`0` = default) |
| `interp` | `string` | — | `""` or `step` (sparse: sample only on change) |
| `dark` | `float64[]` | s since epoch | dark periods as **flat pairs** `[t1, t2, t3, t4, …]` — intervals during which the topic sends no message; each boundary must be a sample time and no sample may fall strictly between (validated by `DarkRule`; see [Data topics](03-data-topics.md#dark-periods)) |

Example (recording dict — note the dict uses `path`/`type`, which the
translator maps to the message's `topic`/`ros_type`):

```python
{"path": "/propulsion/thrust", "name": "thrust", "type": "scalar",
 "units": "N", "frame": "", "t_start": 0.0, "t_end": 600.0,
 "const": False, "interp": "", "max_points": 0,
 "dark": [[150.0, 600.0]],  # no messages between the t=150 and t=600 samples
 "series": {"t": [0.0, 150.0, 600.0], "v": [0.0, 3500.0, 0.0]}}
```

Model class: `DataTopic("/propulsion/thrust", "scalar", {"t": [...], "v": [...]}, name="thrust", units="N")`.

## `Event` — timeline marker

One message per event on `/mviz/events`. Source:
[`missionviz_msgs/msg/Event.msg`](../missionviz_msgs/msg/Event.msg).

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` = event time (absolute) |
| `t` | `float64` | s since epoch | convenience copy of the stamp |
| `name` | `string` | — | e.g. `liftoff`, `staging`, `SECO` |
| `kind` | `string` | — | timeline **sublevel** grouping, e.g. `imported`, `derived`, `milestone`, `configuration` |
| `shape` | `string` | — | marker shape: `circle` · `square` · `triangle` · `diamond` · `star` · `cross` · `pentagon` · `hexagon`; `""` = app default |
| `color` | `string` | — | CSS hex color `#rrggbb` or `#rrggbbaa`; `""` = app default |
| `position_kind` | `uint8` | — | optional location: `0` none · `1` ephemeris · `2` relative |
| `ephemeris` | `missionviz_msgs/EphemerisSample` | — | filled when `position_kind=1` |
| `relative` | `missionviz_msgs/RelativeState` | — | filled when `position_kind=2` |

Example (a located event):

```python
{"t": 520.0, "name": "SECO", "kind": "imported",
 "shape": "circle", "color": "#ff9500",
 "position": {"type": "ephemeris", "position": [6.6e6, 0.0, 0.0],
              "frame": 1, "frame_id": "ecef", "object_id": "vehicle"}}
```

Model class: `Event(520.0, "SECO", "imported", shape="circle", color="#ff9500", position=EphemerisPosition((6.6e6, 0.0, 0.0), object_id="vehicle"))`.
Styling is validated per kind group by the `EventStyleRule`: all events of
the same `kind` must share the same non-empty shape and color (see
[Events and segments](04-events-and-segments.md#event-styling-is-defined-in-the-message)).
To place an event by **absolute time** instead of `t`, use
`Recording.add_event_at(absolute, name, kind, position)` or the exported
helper `t_from_absolute(absolute, epoch)` — both compute `t` as seconds
since the recording epoch (see [Generating with the module](08-generating-with-the-module.md#an-event-at-an-absolute-time)).

## `Object` — object snapshots

A **time series** on `/mviz/objects` — one snapshot per object **state
change** (written on change only: born, label, parent, state, geometry);
a new snapshot updates the previous state of the same `id`. Position is
NOT in this message — it lives in the generated TF topics under
`/mviz/tf/` (the object's main TF at `/mviz/tf/<id>`). Source:
[`missionviz_msgs/msg/Object.msg`](../missionviz_msgs/msg/Object.msg).

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` = snapshot time (absolute) |
| `id` | `string` | — | unique object id |
| `label` | `string` | — | display name |
| `parent` | `string` | — | object-tree parent id, `""` = root — **not** the position/TF tree |
| `state` | `uint8` | — | `0` ACTIVE · `1` DEACTIVATED — deactivation kills the object (born = first snapshot, died = last deactivation) · `2` IDLE — alive but not drawn on the map; an idle period runs from the IDLE snapshot to the next ACTIVE/DEACTIVATED snapshot (or the recording end), position topics keep emitting, idle never affects born/died (see [Objects](02-objects.md#idle--alive-but-not-drawn)) |
| `has_geometry` | `bool` | — | `false` → no 3D representation |
| position | — | — | **not in the message** — stored as generated TF topics under `/mviz/tf/` (main TF at `/mviz/tf/<id>`), linked via `/mviz/objects/<id>/tf` (see [Objects](02-objects.md#tf-topics-stored-declared-linked-by-address)) |
| `geometry` | `visualization_msgs/Marker` | — | RViz-style marker (fields below) |

Geometry (`visualization_msgs/Marker`) fields in use:

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `type` | `int32` | — | marker type: `1` cube · `2` sphere · `3` cylinder · `10` mesh (`MESH_RESOURCE`), … |
| `scale` | `geometry_msgs/Vector3` | m | dimensions in metres |
| `color` | `std_msgs/ColorRGBA` | — | `r, g, b, a` in 0..1 |
| `pose` | `geometry_msgs/Pose` | m / — | offset in the object's **body frame** (position + quaternion) |
| `mesh_resource` | `string` | — | mesh file address — glTF/GLB render directly in the app; STL/DAE addresses are stored but need external conversion |

Example (one snapshot inside an object entry — the dict wraps samples as
`{"id": ..., "label": ..., "parent": ..., "samples": [...]}`):

```python
{"t": 0.0, "state": 0,
 "geometry": {"type": "cylinder", "scale": [5.0, 5.0, 20.0],
              "color": [0.8, 0.8, 0.9, 1.0]}}
```

Model classes: `MissionObject("vehicle", "Vehicle")` +
`add_snapshot(0.0, position=EphemerisPosition(...), geometry=PrimitiveGeometry("cylinder", scale=(5.0, 5.0, 20.0)))`.

## `TFRef` — object → main-TF link

A **time series** on `/mviz/objects/<id>/tf` — one record per link
change; the active record at *t* is the latest at or before *t*. Source:
[`missionviz_msgs/msg/TFRef.msg`](../missionviz_msgs/msg/TFRef.msg).

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` = change time (absolute) |
| `topic` | `string` | — | full address of the active generated **main-TF** topic, e.g. `/mviz/tf/vehicle/2`; `""` = no main TF from this time on (an abstract object carries a single empty-address record at born) |

Same full-record-at-change-time pattern as `TopicList` connections: every
change recorded at its timestamp, non-decreasing times, no identical
re-records. **Every object writes at least one record** — besides marking
"no main TF" for abstract objects, the per-object `/tf` connection
creation order is what lets the reader recover the recording's object
order. Sub-TFs are **not** linked here — they connect through the
object's topics list. See [Objects](02-objects.md#tf-topics-stored-declared-linked-by-address).

## `TopicList` — per-object topic connections

A **time series** on the reserved subtopic `/mviz/objects/<id>/topics` —
**full lists, never deltas**. Source:
[`missionviz_msgs/msg/TopicList.msg`](../missionviz_msgs/msg/TopicList.msg).

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` = sample time (absolute) |
| `topics` | `string[]` | — | the full topic paths connected to the object from this time on |

Rules: **every** subscription change during the recording must be recorded as
a new message at the change timestamp; the active list at time t is the
latest message at or before t (empty before the first); an empty list means
no subscriptions from that time on; re-recording an identical list is not
allowed; a topic path may appear in several objects' lists.

Example (recording dict — the object entry's `connections`):

```python
"connections": {"t": [0.0, 10.0],
                "topics": [["/propulsion/thrust", "/telecom/link"],
                           ["/propulsion/thrust"]]}
```

Model classes: `obj.connect(0.0, "/propulsion/thrust", "/telecom/link")` then
`obj.disconnect(10.0, "/telecom/link")` (or `set_topics(t, ...)` for a full list).

## `EphemerisSample` — absolute position and attitude

Used for generated TF topics (main TFs `/mviz/tf/<id>`, sub-TFs
`/mviz/tf/<name>`), event locations, and `ephemeris` data topics. Source:
[`missionviz_msgs/msg/EphemerisSample.msg`](../missionviz_msgs/msg/EphemerisSample.msg).

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` = sample time; `frame_id` e.g. `ecef` |
| `position` | `geometry_msgs/Point` | m | absolute Cartesian position (x, y, z) |
| `velocity` | `geometry_msgs/Vector3` | m/s | absolute velocity |
| `acceleration` | `geometry_msgs/Vector3` | m/s² | absolute acceleration |
| `orientation` | `geometry_msgs/Quaternion` | — | attitude of the object's **body frame** relative to `frame` (ROS field x,y,z,w; module rows `[w,x,y,z]`); identity when not supplied |
| `angular_velocity` | `float64[3]` | rad/s | body angular velocity |
| `covariance` | `float64[36]` | — | row-major 6×6 state covariance |
| `frame` | `uint8` | — | `0` ICRF · `1` ECEF · `2` TEME — the frame the position/velocity/acceleration vectors are expressed in |
| `time_system` | `uint8` | — | `0` UTC · `1` TAI · `2` GPS |
| `center_body` | `string` | — | e.g. `EARTH` |
| `propagator` | `string` | — | optional propagator name |
| `object_id` | `string` | — | object the sample belongs to |

Example:

```python
{"type": "ephemeris", "position": [3852570.0, -5075574.0, 276350.0],
 "velocity": [0.0, 7500.0, 0.0], "frame": 1, "frame_id": "ecef",
 "object_id": "vehicle"}
```

Model class: `EphemerisPosition((3852570.0, -5075574.0, 276350.0), velocity=(0.0, 7500.0, 0.0), object_id="vehicle")` (`frame=1` ECEF is the default).

## `RelativeState` — relative position and attitude

Used for generated TF topics (main TFs `/mviz/tf/<id>/n`, sub-TFs
`/mviz/tf/<name>/n`), event locations, and `relative_state` data topics
(the `/tf/...` edges of the TF tree).
Source:
[`missionviz_msgs/msg/RelativeState.msg`](../missionviz_msgs/msg/RelativeState.msg).

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` = sample time; `frame_id` e.g. `vehicle_body` |
| `reference_id` | `string` | — | reference object id — the **parent** in the position/TF tree |
| `target_id` | `string` | — | target object id — the **child** |
| `frame_type` | `uint8` | — | `0` RIC · `1` BODY — the frame the vectors below are expressed in |
| `position` | `float64[3]` | m | local position in the reference frame |
| `velocity` | `float64[3]` | m/s | local velocity |
| `orientation` | `geometry_msgs/Quaternion` | — | relative attitude (ROS field x,y,z,w; module rows `[w,x,y,z]`) |
| `angular_velocity` | `float64[3]` | rad/s | relative angular velocity |
| `covariance` | `float64[36]` | — | row-major 6×6 covariance |

Example:

```python
{"type": "relative", "reference_id": "vehicle", "target_id": "antenna",
 "frame_type": 1, "frame_id": "vehicle_body",
 "position": [0.0, 0.0, 6.0], "orientation": [1.0, 0.0, 0.0, 0.0]}
```

Model class: `RelativePosition("vehicle", "antenna", (0.0, 0.0, 6.0))`.

## Standard ROS messages for data topics

Data topics live under their own structure and use standard ROS messages,
selected by their display `kind`:

| `kind` | ROS message | Series columns |
|---|---|---|
| `scalar` | `std_msgs/Float64` | `t`, `v` (one number per sample) |
| `text` | `std_msgs/String` | `t`, `v` (one string per sample) |
| `quaternion` | `geometry_msgs/QuaternionStamped` | `t`, `q` rows `[w, x, y, z]` |
| `matrix` | `std_msgs/Float64MultiArray` | `t`, `v` (one row-major matrix per sample); optional per-row/column names ride in the dimension labels as `mviz-row-labels:[...]` / `mviz-column-labels:[...]` JSON |
| `ephemeris` | `missionviz_msgs/EphemerisSample` | the message above |
| `relative_state` | `missionviz_msgs/RelativeState` | the message above |

The kind → ROS type mapping lives in `missionviz_msgs/bagio.py`
(`ROS_TYPE_FOR_KIND`); the matrix label convention in
`missionviz_msgs/matrix.py`. Messages planned for incorporation (video,
sound, markers, primitives, …) are specified in
[Message extensions (planned)](07-message-extensions.md).

## Matrix topics — the `Float64MultiArray` convention

Data topics of kind `matrix` (see the kind table above) use the standard
`std_msgs/Float64MultiArray` — no custom message type. One message per
sample; the matrix structure lives entirely in `layout` + `data`:

| Part | Definition |
|---|---|
| `layout.dim` | exactly **two** dimensions |
| `layout.dim[0]` | the **rows**: `size` = number of rows, `stride` = rows × cols, `label` = row names (below) |
| `layout.dim[1]` | the **columns**: `size` = number of columns, `stride` = cols, `label` = column names (below) |
| `layout.data_offset` | `0` |
| `data` | `float64[]`, **row-major**: element (r, c) is `data[r * cols + c]`; length = rows × cols |

**Row/column names.** ROS dimension labels name a *dimension*, not each
row or column, so MissionViz carries optional per-row/per-column names as
namespaced JSON inside the two label strings:

| Label | Content |
|---|---|
| `dim[0].label` | `mviz-row-labels:["a","b"]` — JSON array of row names (one per row), or plain `rows` when unnamed |
| `dim[1].label` | `mviz-column-labels:["x","y"]` — JSON array of column names (one per column), or plain `columns` |

Other ROS consumers can ignore the prefix and read the numeric payload
normally. The reader only accepts a label list whose length matches the
dimension size — otherwise the names are dropped (never an error).

**Series shape (recording dict):**

```python
{"path": "/payload/inertia", "name": "inertia", "type": "matrix",
 "units": "kg m^2", "frame": "body", "t_start": 0.0, "t_end": 1.0,
 "const": False, "interp": "", "max_points": 0,
 "series": {"t": [0.0, 1.0],
            "v": [[[1.0, 2.0], [3.0, 4.0]],     # sample 0: a 2x2 matrix (list of rows)
                  [[5.0, 6.0], [7.0, 8.0]]],    # sample 1
            "row_labels": ["a", "b"], "column_labels": ["x", "y"]}}
```

- `v` holds one nested row-major matrix per sample (a list of rows); every
  sample must be two-dimensional and rectangular, and the label lists must
  match the matrix shape exactly (a mismatch is a generation error).
- Model class: `DataTopic(path, "matrix", series, ...)`; the writer encodes
  each sample with `matrix_fields()` (`missionviz/translator/rosbag.py`),
  the reader decodes with `matrix_from_message()` (`missionviz_msgs/matrix.py`).

**On the wire:** matrix windows are served as a JSON envelope rather than
flat binary columns, and decimation selects whole matrices — the same sample
indices apply to values and labels.
