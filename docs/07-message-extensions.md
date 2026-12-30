# 7 · Message extensions (planned)

This page specifies **messages planned for incorporation** into MissionViz —
standard ROS messages and RViz `visualization_msgs` markers. **None of these
are implemented yet**: each entry names the standard message that would carry
the data, a parameter table (type · units · definition) in the same style as
the [Message reference](06-message-reference.md), and one example definition.
The currently implemented messages are documented in
[Message reference](06-message-reference.md); the module that writes
recordings is documented in [Generating with the module](08-generating-with-the-module.md).

Conventions (same as the [Message reference](06-message-reference.md)):

- **Time** — `header.stamp` carries the absolute time (recording epoch + t).
- **Quaternions** — module/wire rows are `[w, x, y, z]`; ROS
  `geometry_msgs/Quaternion` fields are `(x, y, z, w)`.
- **Examples** show the message **fields dict** — the shape the translator's
  field builders produce (e.g. `marker_fields()` in
  `missionviz/translator/bagio.py`).

## Marker fields common to all RViz markers

Lines, dots, polygons, vectors and shapes below are all
`visualization_msgs/Marker` messages — they share these fields (source:
[`visualization_msgs/Marker`](https://docs.ros.org/en/noetic/api/visualization_msgs/html/msg/Marker.html)):

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` = sample time; `frame_id` = the frame the marker is drawn in (e.g. `ecef`, `vehicle_body`) |
| `ns` | `string` | — | namespace — groups markers (e.g. `trajectory`) |
| `id` | `int32` | — | marker id within the namespace (same ns+id replaces the previous marker) |
| `type` | `int32` | — | marker type — see each section below |
| `action` | `int32` | — | `0` add/modify · `2` delete · `3` delete all |
| `pose` | `geometry_msgs/Pose` | m / — | marker origin offset in `header.frame_id` |
| `scale` | `geometry_msgs/Vector3` | m | dimensions — meaning depends on `type` (per section below) |
| `color` | `std_msgs/ColorRGBA` | — | `r, g, b, a` in 0..1 (used when `colors` is empty) |
| `lifetime` | `duration` | s | how long the marker stays visible (`0` = forever) |
| `frame_locked` | `bool` | — | when true, the marker is re-transformed every frame |
| `points` | `geometry_msgs/Point[]` | m | vertices — meaning depends on `type` |
| `colors` | `std_msgs/ColorRGBA[]` | — | optional per-point colors (one per entry in `points`) |

Marker type constants: `0` ARROW · `1` CUBE · `2` SPHERE · `3` CYLINDER ·
`4` LINE_STRIP · `5` LINE_LIST · `6` CUBE_LIST · `7` SPHERE_LIST · `8` POINTS ·
`9` TEXT_VIEW_FACING · `10` MESH_RESOURCE · `11` TRIANGLE_LIST.

## Video — `sensor_msgs/Image`

Standard ROS1 image message (source:
[`sensor_msgs/Image`](https://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/Image.html)).
One message per frame; the frame rate is the message rate.

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` = frame time; `frame_id` = camera frame |
| `height` | `uint32` | px | image height (rows) |
| `width` | `uint32` | px | image width (columns) |
| `encoding` | `string` | — | pixel format, e.g. `rgb8`, `bgr8`, `mono8`, `bayer_rggb8` |
| `is_bigendian` | `uint8` | — | `0` little-endian · `1` big-endian |
| `step` | `uint32` | bytes | bytes per row (`width × channels × bytes-per-channel`) |
| `data` | `uint8[]` | bytes | raw pixel data, row-major, `height × step` bytes |

Example (fields dict):

```python
{"header": {"stamp": 0.0, "frame_id": "cam_front"},
 "height": 480, "width": 640, "encoding": "rgb8",
 "is_bigendian": 0, "step": 1920, "data": bytes(480 * 1920)}
```

**Bag-size note:** raw images are heavy — `sensor_msgs/CompressedImage`
(`format` string e.g. `jpeg` + `data` bytes) stores the same frames far more
compactly and is the recommended carrier for video in a `.bag`.

## Sound — `audio_msgs/AudioStamped`

From the ROS `audio_common` package ( **not** part of `common_msgs` — the
package must be added as a dependency). Source:
[`audio_msgs/Audio`](https://docs.ros.org/en/noetic/api/audio_msgs/html/msg/Audio.html).

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `header` | `std_msgs/Header` | — | `stamp` = sample time; `frame_id` = microphone frame |
| `audio.format` | `string` | — | container format, e.g. `wave` |
| `audio.sample_rate` | `uint32` | Hz | sampling rate, e.g. `44100` |
| `audio.sample_format` | `string` | — | sample encoding, e.g. `S16LE` |
| `audio.channels` | `uint8` | — | number of channels (1 = mono, 2 = stereo) |
| `audio.data` | `uint8[]` | bytes | raw PCM samples (`channels × samples × bytes-per-sample`) |

Example (fields dict):

```python
{"header": {"stamp": 0.0, "frame_id": "mic_cabin"},
 "audio": {"format": "wave", "sample_rate": 44100, "sample_format": "S16LE",
           "channels": 2, "data": bytes(44100 * 2 * 2)}}   # 1 s of stereo S16LE
```

**Dependency-free alternative:** raw PCM in `std_msgs/UInt8MultiArray` with
the format metadata (rate, channels, encoding) carried in the topic's
`TopicInfo` catalog entry.

## Lines — Marker `LINE_STRIP` (4) / `LINE_LIST` (5)

Polylines drawn on the globe (trajectories, cables, borders). Uses the common
marker fields above plus:

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `type` | `int32` | — | `4` LINE_STRIP (points connected in order) · `5` LINE_LIST (points connected in pairs: 0-1, 2-3, …) |
| `scale.x` | `float64` | m | line width |
| `points` | `geometry_msgs/Point[]` | m | the vertices, in `header.frame_id` |
| `colors` | `std_msgs/ColorRGBA[]` | — | optional per-vertex colors (gradients along the line) |

Example (a trajectory line strip):

```python
{"header": {"frame_id": "ecef"}, "ns": "trajectory", "id": 1,
 "type": 4, "action": 0,
 "scale": {"x": 2.0, "y": 0.0, "z": 0.0},
 "color": {"r": 1.0, "g": 0.6, "b": 0.0, "a": 1.0},
 "points": [{"x": 6.5e6, "y": 0.0, "z": 0.0},
            {"x": 6.51e6, "y": 1.0e3, "z": 0.0},
            {"x": 6.52e6, "y": 2.0e3, "z": 0.0}]}
```

## Dots — Marker `POINTS` (8) / `SPHERE_LIST` (7)

Sets of discrete points (samples, impacts, waypoints):

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `type` | `int32` | — | `8` POINTS (screen-facing dots) · `7` SPHERE_LIST (3D spheres, one per point) |
| `scale.x` / `scale.y` | `float64` | m | dot width / height (`POINTS`) or sphere diameter (`SPHERE_LIST`) |
| `points` | `geometry_msgs/Point[]` | m | one entry per dot |
| `colors` | `std_msgs/ColorRGBA[]` | — | optional per-dot colors |

Example (impact dots):

```python
{"header": {"frame_id": "ecef"}, "ns": "impacts", "id": 2,
 "type": 8, "action": 0,
 "scale": {"x": 0.05, "y": 0.05, "z": 0.0},
 "color": {"r": 1.0, "g": 0.0, "b": 0.0, "a": 1.0},
 "points": [{"x": 6.4e6, "y": 1.0e5, "z": 0.0},
            {"x": 6.3e6, "y": -2.0e5, "z": 0.0}]}
```

## Polygons (made of a list of lines)

Outlines are a **closed LINE_STRIP** (repeat the first point at the end);
independent edges use LINE_LIST; **filled** polygons use `TRIANGLE_LIST`
(11) with points in triples:

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `type` | `int32` | — | `4` closed LINE_STRIP (outline) · `5` LINE_LIST (edge list) · `11` TRIANGLE_LIST (filled, points in triples) |
| `scale.x` | `float64` | m | outline width (line types) |
| `points` | `geometry_msgs/Point[]` | m | outline vertices (first repeated last) or triangle vertices |

Example (a rectangle outline in the body xy-plane):

```python
{"header": {"frame_id": "vehicle_body"}, "ns": "footprint", "id": 3,
 "type": 4, "action": 0,
 "scale": {"x": 0.1, "y": 0.0, "z": 0.0},
 "color": {"r": 0.2, "g": 0.8, "b": 1.0, "a": 1.0},
 "points": [{"x": 0.0, "y": 0.0, "z": 0.0}, {"x": 4.0, "y": 0.0, "z": 0.0},
            {"x": 4.0, "y": 2.0, "z": 0.0}, {"x": 0.0, "y": 2.0, "z": 0.0},
            {"x": 0.0, "y": 0.0, "z": 0.0}]}   # closed: first point repeated
```

## Vectors (forces, velocity, and more) — Marker `ARROW` (0)

Arrows display vector quantities on the globe; the raw values travel in
standard geometry messages (table below).

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `type` | `int32` | — | `0` ARROW |
| `points` | `geometry_msgs/Point[]` | m | exactly two entries: `points[0]` = tail, `points[1]` = head — the arrow's length encodes the magnitude |
| `scale.x` | `float64` | m | shaft diameter |
| `scale.y` | `float64` | m | head diameter |
| `scale.z` | `float64` | m | head length (when `0`, the head is auto-sized) |
| `color` | `std_msgs/ColorRGBA` | — | arrow color |

Example (a velocity vector):

```python
{"header": {"frame_id": "ecef"}, "ns": "vectors", "id": 4,
 "type": 0, "action": 0,
 "scale": {"x": 0.5, "y": 1.0, "z": 2.0},
 "color": {"r": 0.2, "g": 1.0, "b": 0.4, "a": 1.0},
 "points": [{"x": 6.5e6, "y": 0.0, "z": 0.0},
            {"x": 6.5e6, "y": 7.5e3, "z": 0.0}]}   # 7.5 km/s along +y
```

Raw vector values use standard geometry messages:

| Quantity | Message | Units |
|---|---|---|
| velocity / any 3-vector | `geometry_msgs/Vector3Stamped` | m/s (or the quantity's unit) |
| force + torque | `geometry_msgs/WrenchStamped` | N · N·m |
| linear + angular velocity | `geometry_msgs/TwistStamped` | m/s · rad/s |
| linear + angular acceleration | `geometry_msgs/AccelStamped` | m/s² · rad/s² |

## Basic 3D shapes — Marker `CUBE` (1) / `SPHERE` (2) / `CYLINDER` (3) / `MESH_RESOURCE` (10)

The same primitives already used for object geometry (see the
[Object geometry table](06-message-reference.md#object--object-snapshots)) —
here as free-standing markers:

| Parameter | Type | Units | Definition |
|---|---|---|---|
| `type` | `int32` | — | `1` CUBE · `2` SPHERE · `3` CYLINDER · `10` MESH_RESOURCE |
| `scale` | `geometry_msgs/Vector3` | m | cube: side lengths · sphere: diameters · cylinder: diameter, diameter, height |
| `pose` | `geometry_msgs/Pose` | m / — | shape center + orientation in `header.frame_id` |
| `mesh_resource` | `string` | — | mesh file address (type 10 only; glTF/GLB render directly) |
| `color` | `std_msgs/ColorRGBA` | — | shape color |

Example (a cube marker):

```python
{"header": {"frame_id": "vehicle_body"}, "ns": "shapes", "id": 5,
 "type": 1, "action": 0,
 "pose": {"position": {"x": 0.0, "y": 0.0, "z": 1.0},
          "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
 "scale": {"x": 2.0, "y": 1.0, "z": 0.5},
 "color": {"r": 0.7, "g": 0.7, "b": 0.8, "a": 1.0}}
```

## Basic 2D shapes

RViz markers are 3D — 2D shapes are **flat markers drawn in a plane**:

| Shape | Carrier | Definition |
|---|---|---|
| filled rectangle / ellipse | CUBE (1) / SPHERE (2) with one `scale` axis ≈ `0` | flat solid in the marker's plane |
| outline (rectangle, circle, …) | closed LINE_STRIP (4) | vertices in the plane; a circle is approximated by N points |
| text label | TEXT_VIEW_FACING (9) | `text` string; `scale.z` = text height (m); always faces the camera |
| filled polygon | TRIANGLE_LIST (11) | triangle fan in the plane |

Example (a text label):

```python
{"header": {"frame_id": "vehicle_body"}, "ns": "labels", "id": 6,
 "type": 9, "action": 0,
 "pose": {"position": {"x": 0.0, "y": 0.0, "z": 3.0},
          "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
 "scale": {"x": 0.0, "y": 0.0, "z": 1.0},
 "color": {"r": 1.0, "g": 1.0, "b": 1.0, "a": 1.0},
 "text": "PAYLOAD BAY"}
```

Note: true 2D rendering (axes, grids) belongs to the app's 2D plot panes,
not to globe markers.

## int, float, string — `std_msgs` primitives

| Value | Message | Field | Units | Definition |
|---|---|---|---|---|
| int | `std_msgs/Int32` (or `Int64`) | `data` (`int32`/`int64`) | count or unitless | **new kind** (`int`) — whole-number telemetry (counters, modes, GPIO states) |
| float | `std_msgs/Float64` | `data` (`float64`) | per topic | **already implemented** as the `scalar` kind (see [Message reference](06-message-reference.md#standard-ros-messages-for-data-topics)) |
| string | `std_msgs/String` | `data` (`string`) | — | **already implemented** as the `text` kind (same link) |

Example (fields dicts):

```python
{"data": 42}                  # std_msgs/Int32  — e.g. a mode counter
{"data": 3.14159}             # std_msgs/Float64 — existing `scalar` kind
{"data": "NOMINAL"}           # std_msgs/String  — existing `text` kind
```

Adding `int` means one new entry in `ROS_TYPE_FOR_KIND`
(`missionviz_msgs/bagio.py`) plus reader/writer support — float and string
need nothing.

## Other messages worth considering (for later review)

Standard ROS and RViz messages that could be interesting to add later:

**Sensors**
- `sensor_msgs/PointCloud2` — 3D point clouds (lidar, depth cameras)
- `sensor_msgs/LaserScan` — 2D laser scanner rings
- `sensor_msgs/CompressedImage` — jpeg/png frames (smaller bags than raw `Image`)
- `sensor_msgs/Imu` — orientation, angular velocity, linear acceleration + covariances
- `sensor_msgs/MagneticField` — magnetometer (tesla)
- `sensor_msgs/FluidPressure` — pressure (pascal)
- `sensor_msgs/Temperature` — temperature (celsius)
- `sensor_msgs/Range` — sonar / infrared range (m)
- `sensor_msgs/JointState` — joint position / velocity / effort (rad, rad/s, N·m)
- `sensor_msgs/Joy` — joystick axes and buttons

**Navigation & geometry**
- `nav_msgs/Odometry` — pose + twist with covariance
- `nav_msgs/Path` — a sequence of poses (planned or driven paths)
- `geometry_msgs/PoseStamped` / `PoseArray` — single poses / sets of poses
- `geometry_msgs/TwistStamped` / `AccelStamped` — velocities / accelerations with header
- `shape_msgs/Mesh`, `Plane`, `SolidPrimitive` — raw geometry definitions

**Visualization**
- `visualization_msgs/MarkerArray` — many markers in one message
- `visualization_msgs/InteractiveMarker` — interactive 3D controls (RViz)

**System**
- `diagnostic_msgs/DiagnosticArray` — system health / diagnostics
- `std_msgs/Bool`, `std_msgs/UInt8MultiArray` — flags, raw byte blobs
- `rosgraph_msgs/Clock` — simulation clock
- `tf2_msgs/TFMessage` — raw TF broadcasts (note: MissionViz derives its
  position/TF tree from `RelativeState` instead — see
  [Objects](02-objects.md))
