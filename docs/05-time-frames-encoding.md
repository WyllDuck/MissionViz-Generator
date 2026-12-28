# 5 · Time, frames and encoding

## Time: one epoch, relative `t`, absolute stamps

- The recording declares an **epoch** (ISO-8601 UTC, e.g. `2026-01-01T08:30:00Z`)
  in `/mviz/meta`.
- Every time value in the format is **`t` = seconds since that epoch**.
- Every message's `header.stamp` is the **absolute** time: `epoch + t` in
  nanoseconds. The latched `/mviz/meta` message is stamped at `t = 0`.

```mermaid
flowchart LR
    epoch["epoch<br/>2026-01-01T08:30:00Z"] -->|"+ t seconds"| stamp["header.stamp<br/>(absolute, nanoseconds)"]
    t["t = 152.0 s<br/>(staging)"] --> stamp
```

## Reference frames

| Message | Field | Values | Meaning |
|---|---|---|---|
| `EphemerisSample` | `frame` | `0 = ICRF` · `1 = ECEF` · `2 = TEME` | frame the absolute position/velocity/acceleration is expressed in; the app rotates ICRF/TEME into Earth-fixed at sample time |
| `EphemerisSample` | `time_system` | `0 = UTC` · `1 = TAI` · `2 = GPS` | time scale of the samples |
| `EphemerisSample` | `center_body` | e.g. `EARTH` | central body |
| `RelativeState` | `frame_type` | `0 = RIC` · `1 = BODY` | frame of the local position: radial/intrack/cross-track, or the reference object's **body frame** |

`TopicInfo.frame` (catalog) is a free-form display hint (`ecef`, `wgs84`,
`body`, ...).

## Quaternions: `[w, x, y, z]`

All quaternion rows in the format are **`[w, x, y, z]`** (ROS/math order) —
`RelativeState.orientation`, `EphemerisSample.orientation`,
`geometry_msgs/QuaternionStamped` series, marker poses. Note for anyone
binding to a graphics library: Cesium's `Quaternion(x, y, z, w)` constructor
takes **x first**, so the app converts with
`new Cesium.Quaternion(q[1], q[2], q[3], q[0])`. Identity is `[1, 0, 0, 0]`
in file order.

## Attitude: which frame is a quaternion expressed in?

- **`RelativeState.orientation`** — target body frame relative to the
  **reference object's frame** (`frame_type`: BODY or RIC). These edges build
  the position/TF tree; absolute attitude = parent attitude ⊗ relative
  orientation.
- **`EphemerisSample.orientation`** — object body frame relative to the
  ephemeris **`frame`** (ECEF, ICRF or TEME — the same frame as the position
  vectors). With `frame = ECEF` (the common case) it is already an absolute
  ECEF attitude; the app rotates it into ECEF for inertial frames with the
  same time-dependent Earth-orientation matrices used for positions.
  Identity `[1,0,0,0]` when the generator supplies no attitude.
- **`/attitude/<id>` quaternion topics** (`geometry_msgs/QuaternionStamped`)
  — ordinary quaternion **data series**, plottable like any other topic.
  Globe model orientation does not read them: it uses the ephemeris stream's
  own `orientation` when present, or the TF-graph pose for relative objects.
  To embed an absolute attitude, carry it in `EphemerisSample.orientation`
  (see the helpers below).

To embed an absolute attitude from a body-in-ENU program, the `missionviz`
module provides the exact helpers (verified numerically against Cesium):

```python
from missionviz.model import enu_to_ecef_quaternion, quaternion_multiply
q_ecef = quaternion_multiply(enu_to_ecef_quaternion(lat_deg, lon_deg), q_body_enu)
# -> EphemerisPosition(..., orientation=q_ecef)   or a series "orientation" column
```

## Wire encoding — how the app reads series fast

The file itself is a standard ROS1 bag. On top of it, the app's server reads
**windowed columnar series** and serves them to the browser as a compact
binary envelope:

```text
┌──────────────────────────────────────────────────────────────┐
│ uint32 LE: header length (H)                                 │
├──────────────────────────────────────────────────────────────┤
│ JSON header (H bytes):                                       │
│   topic, ros_type, encoding, count, wire_version,            │
│   columns: [{name, dtype, offset, bytes}, ...],              │
│   string_columns: {frame_id: [...], reference_id: [...], …}  │
├──────────────────────────────────────────────────────────────┤
│ raw little-endian column buffers (f8/f4/i4/u1),              │
│ column-major, `count` samples each                           │
└──────────────────────────────────────────────────────────────┘
```

- `wire_version: 2` marks complex types (`ephemeris`, `relative_state`,
  `matrix`) that carry per-sample JSON **string columns** alongside the
  numeric columns.
- `String` topics are served as small JSON instead of the binary envelope.
- Reads are **windowed** (`t0`/`t1`) and **decimated** server-side to
  `max_points` (default 2000, per-topic overridable via `TopicInfo.max_points`),
  LRU-cached, with ETag/304 support. Raw inspection endpoints
  (`/api/topic-text`, `/api/topic-message`) always return the full,
  undecimated messages.

## Summary of conventions

| Convention | Value |
|---|---|
| Time base | `t` seconds since the recording epoch; stamps absolute (epoch + t) |
| Position units | metres, ECEF unless `frame` says otherwise |
| Angles | radians in messages; degrees only in LLA topics (`lat`, `lon`) |
| Quaternions | `[w, x, y, z]` rows |
| Compression | lz4 chunks inside the ROS1 bag |
| Atomicity | writers publish via temp file + rename, so readers never see a half-written bag |
