# 3 · Data topics

Data topics carry the actual measurements: telemetry, ephemerides, attitude,
matrices, text. They live under **their own structure** — the path says
nothing about ownership (objects connect to them explicitly, see
[Objects](02-objects.md)).

## The kind → message type mapping

Every data topic has a display **kind** that selects its ROS message type and
its series columns:

| Kind | ROS message type | Series columns | Typical use |
|---|---|---|---|
| `scalar` | `std_msgs/Float64` | `t`, `v` | telemetry: altitude, thrust, voltage, link quality |
| `text` | `std_msgs/String` | `t`, `v` | mode flags, status strings, firmware versions |
| `quaternion` | `geometry_msgs/QuaternionStamped` | `t`, `q` rows `[w, x, y, z]` | attitude |
| `position_lla` | `sensor_msgs/NavSatFix` | `t`, `lat`, `lon`, `alt` | **legacy** ground tracks — never an object's position |
| `ephemeris` | `missionviz_msgs/EphemerisSample` | `t`, `position`, `velocity`, `acceleration` (N×3) + string columns `frame_id`, `center_body`, `object_id`, `propagator` | absolute state series |
| `relative_state` | `missionviz_msgs/RelativeState` | `t`, `position`, `velocity` (N×3), `orientation` (N×4) + string columns `reference_id`, `target_id`, `frame_id` | relative/TF state series — these edges build the position tree |
| `matrix` | `std_msgs/Float64MultiArray` | `t`, `v` (N×R×C) + row/column labels | labeled matrices, e.g. aerodynamic coefficients |

String metadata columns (`frame_id`, `reference_id`, ...) ride along as
per-sample string columns in the wire encoding (see
[Time, frames and encoding](05-time-frames-encoding.md)); a single value is
broadcast across the whole series.

## The catalog entry (TopicInfo)

Every data topic is declared once in the latched `/mviz/meta` catalog, inside
`RecordingMeta.topics[]` — this is what makes the bag self-describing
(`rostopic list`/`info` style):

| Field | Meaning |
|---|---|
| `topic` | full path, e.g. `/telecom/link_quality` |
| `name` | display name, e.g. `link_quality` |
| `ros_type` | ROS1 message type, e.g. `std_msgs/Float64` |
| `units` | `""`, one unit, or comma-joined units (`"deg,deg,m"` for positions) |
| `frame` | `""` or a frame name (`ecef`, `wgs84`, `body`, ...) |
| `t_start` / `t_end` | topic lifetime, seconds since epoch — a topic can live shorter than the recording (e.g. booster thrust stops at staging) |
| `const` | constant topic: a single sample (shown as a zebra row in the UI) |
| `interp` | `""` or `"step"` — sparse topics sample only on change |
| `max_points` | server-side decimation cap for this topic (`0` = the default, 2000) |

## Lifetimes and sparsity

```text
recording:  |----------- 6000 s -----------|
booster thrust:  |----- 0 … 152 s -----|        ← topic dies at staging
mode (text):      •0        •152      •520      ← step topic: 3 messages only
link quality:   ••••••••••••••••••••••••••••••   ← 1 Hz, 601 samples
```

- A topic's samples must stay inside its `[t_start, t_end]` window.
- `interp = "step"` marks sparse/step-held topics (one message per change).
- `max_points` caps how many samples the app loads per topic for display;
  raw inspection always reads the full, undecimated messages.

## Example paths in the demo recording

```text
/ephemeris/<object>                 absolute state per object
/tf/<object>                        relative state edges (position tree)
/attitude/<object>                  orientation quaternions
/status/<object>/...                alt, speed, mode, status, fw_version
/propulsion/<object>/thrust
/telecom/link_quality, /telecom/<object>/datalink_throughput
/electrical/battery_voltage, /electrical/<object>/power_consumption
/aero/vehicle/Cd, /aero/vehicle/Cm  labeled 3×3 matrices
/earth/...                          environment topics (sun, wind, atmosphere)
```
