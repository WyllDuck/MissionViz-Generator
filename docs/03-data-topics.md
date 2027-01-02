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
| `ephemeris` | `missionviz_msgs/EphemerisSample` | `t`, `position`, `velocity`, `acceleration` (N×3), `orientation` (N×4 `[w,x,y,z]`), `angular_velocity` (N×3), `covariance` (N×36) + string columns `frame_id`, `center_body`, `object_id`, `propagator` | absolute state series **with attitude** |
| `relative_state` | `missionviz_msgs/RelativeState` | `t`, `position`, `velocity` (N×3), `orientation` (N×4) + string columns `reference_id`, `target_id`, `frame_id` | relative/TF state series — these edges build the position tree |
| `matrix` | `std_msgs/Float64MultiArray` | `t`, `v` (N×R×C) + row/column labels | labeled matrices, e.g. aerodynamic coefficients |

> **Note:** the `ephemeris` / `relative_state` kinds also cover the
> **module-generated TF topics** under `/mviz/tf/` (main TFs at
> `/mviz/tf/<id>`, sub-TF frames at `/mviz/tf/<name>`) — the one
> system-owned exception to "data topics live under their own structure"
> (see [Objects](02-objects.md#tf-topics-stored-declared-linked-by-address)).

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
| `dark` | dark periods `[(t1, t2), …]` during which the topic sends **no message** — see [Dark periods](#dark-periods) |

## Constants vs regular topics

A **constant is not a separate kind of topic** — it is a regular data topic
whose catalog entry declares `const = true`. The distinction is **declared
metadata, never inferred from the data**: the reader does not look at the
samples to decide whether a topic is constant (a one-sample topic *without*
the flag is treated as an ordinary short-lived topic).

By convention a constant topic carries **exactly one sample** and is usually
flagged `interp = "step"` as well, while its `[t_start, t_end]` window can
still span the whole recording — the single value is held for the entire
window:

```text
regular topic:                    const topic (declared const=true):
  t:  ••••••••••••••••••••          t:  •
  v:  varies over time              v:  one value, held for [t_start, t_end]
  catalog: const=false              catalog: const=true, interp="step"
```

- **Matrix constants** (`/aero/vehicle/Cd`, `/aero/vehicle/Cm`) use the same
  mechanism with `kind = "matrix"`: one sample whose value is the nested
  row-major matrix plus row/column labels.
- `const` and `interp = "step"` are **independent flags** — they are usually
  set together for constants, but a step topic can have many samples (values
  that change occasionally), and the app treats both the same way when
  sampling (see below).

How the app uses the flag:

| Where | Behavior for `const` topics |
|---|---|
| Timeline row | gray **45° zebra stripe** across the lane + a `const` tag next to the name |
| Value readouts (pins, HUD) | **hold the last value** (last sample ≤ t) — same as step topics; regular topics use the *nearest* sample |
| 2D plots | drawn as a **step line** (`stepped: "before"`), like step topics |
| Row tooltip | shows "· constant" |

## The `interp` flag — values in use today

`TopicInfo.interp` is a free-form string; the format definition documents
`"" | "step"`, but nothing validates the value set — the writer passes it
through and the reader only special-cases `"step"`. Three values appear in
practice today:

| Value | Where it is used | Behavior today |
|---|---|---|
| `""` (empty, default) | most topics (ephemeris, attitude, most scalars) | regular topic: nearest-sample readouts, normal line in plots |
| `"step"` | sparse/step-held topics — demo helpers (`const_topic`, `matrix_const_topic`, `text_topic`, `step_topic`), notebook `mode` and booster thrust | **hold last value** at read time (last sample ≤ t); **step line** in 2D plots; tooltip "· step (sparse samples)" |
| `"linear"` | notebook scalar topics (altitude, speed, link quality) | **no distinct behavior** — falls into the default branch, i.e. identical to `""` today (nearest sample, normal line). Not documented in `TopicInfo.msg`. |

Consumers of the flag, completely:

| Consumer | Uses `interp` for |
|---|---|
| Value readouts (`state.js` `sampleIndexAt`) | `step`/`const` → hold last sample ≤ t; anything else → nearest sample |
| 2D plot curves (`plot2d.js`) | `step`/`const` → Chart.js `stepped: "before"` (step line); else normal line (`tension: 0.1`) |
| Timeline tooltip | shows "· step (sparse samples)" |
| Server catalog + decimation | pass-through only — decimation is a uniform stride, **not** interp-aware |
| `missionviz` module | stored on `DataTopic`, passed to the catalog; **no validation** of the value set |

**Open points for the format (preliminary):** `"linear"` is used by the
notebook but is currently a no-op alias of `""`; and no rule enforces
"`const` ⇒ exactly one sample". Both are candidates to settle when the format
is next revised — e.g. document `"linear"` as an explicit alias, define real
additional interpolation modes, and/or validate the value set in the
generation rules.

## Dark periods

A topic can go **dark**: periods during which it sends no message at all
(e.g. a sensor that is powered off, a link that drops). The catalog entry
declares them in `TopicInfo.dark` as a list of `(t1, t2)` intervals —
seconds since epoch, like every other time in the format:

```text
link quality:   ••••••        ••••••••••
                0    100      200       600   ← samples
dark:                  [100 … 200)              ← silent between two messages
```

**Why it exists:** without `dark`, a consumer cannot distinguish "the value
genuinely held steady" from "the topic was silent" — `interp`/`step` sampling
would hold or interpolate across the gap and read wrong data (a stale value
presented as current). A dark interval marks a **real gap between two
consecutive messages**, so readers know not to interpret data across it.

**Wire format:** `TopicInfo.dark` is a flat `float64[]` of pairs
`[t1, t2, t3, t4, …]`. The `missionviz` module API (`DataTopic(dark=…)`) and
the catalog JSON use a list of pairs `[[t1, t2], …]`; the writer flattens and
the reader un-flattens. The catalog key is present only when non-empty.

**Validation** — structure is checked when the `DataTopic` is constructed
(entries must be `(t1, t2)` pairs of finite numbers); semantics are enforced
by the `DarkRule` at `generate()` time (fail-fast, like every other rule):

| Check | Rule |
|---|---|
| Well-defined interval | `t1 < t2` strictly, both inside `[0, duration_s]` |
| Boundaries are real messages | each `t1`/`t2` **must be an actual sample time** of the topic — a dark boundary needs a topic message defined to be valid |
| The gap is real | **no sample may fall strictly between** `t1` and `t2` — a topic cannot send messages while dark |
| Ordering | intervals are time-ordered and non-overlapping (consecutive intervals may share a boundary sample) |

**Consumer contract:** across a dark interval a reader must not interpolate
or hold a value as if it were current — the topic has no data there. (How the
app visualizes dark gaps in plots and readouts is a separate, follow-up
change; the field is carried in the catalog for consumers today.)

**Terminology — dark vs idle:** `dark` is **topic-level** silence (this
section): the topic sends no messages. `idle` is an **object state**
([Objects](02-objects.md#alive-and-dead-the-state-lifecycle)): the object
remains alive but is not drawn on the map. The two are independent
mechanisms and can co-occur (e.g. a docked shuttle is idle *and* its
topics go dark).

## Lifetimes and sparsity

```text
recording:  |----------- 6000 s -----------|
booster thrust:  |----- 0 … 152 s -----|        ← topic dies at staging
mode (text):      •0        •152      •520      ← step topic: 3 messages only
link quality:   ••••••••••••••••••••••••••••••   ← 1 Hz, 601 samples
```

- A topic's samples must stay inside its `[t_start, t_end]` window.
- `interp = "step"` marks sparse/step-held topics (one message per change).
- `dark = [(t1, t2), …]` declares silent periods — real gaps between
  consecutive messages (see [Dark periods](#dark-periods)).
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
