# 2 · Objects

Objects are the actors of a recording: vehicles, boats, subsystems — and
abstract concepts like a telecom network. They are **not** declared in the
catalog; they are defined by a **time series of full snapshots** on the
reserved topic `/mviz/objects` (one `missionviz_msgs/Object` message per
object per update).

## Two different trees — the key concept

A recording carries **two independent trees**, and confusing them is the most
common mistake when reading the format:

```mermaid
flowchart TB
    subgraph object_tree["OBJECT TREE — Object.parent (ownership / labels)"]
        direction TB
        vehicle["vehicle"]
        vehicle --> bay["electronics_bay"]
        bay --> antenna["antenna"]
        vehicle --> booster["booster"]
        kick["kick_stage"] --> sat["satellite"]
    end
    subgraph tf_tree["POSITION / TF TREE — RelativeState reference_id → target_id"]
        direction TB
        v2["vehicle"]
        v2 -->|"relative position"| bay2["electronics_bay"]
        v2 -->|"relative position"| ant2["antenna"]
        v2 -->|"relative position"| boo2["booster"]
    end
```

| Tree | Built from | Meaning |
|---|---|---|
| **Object tree** | `Object.parent` (one parent id per object, `""` = root) | Ownership and labeling — how the timeline indents rows and groups objects. Antenna is a child of the bay here. |
| **Position / TF tree** | `RelativeState.reference_id` → `target_id` edges | Where things actually are: a relative position is measured **in the reference object's body frame**. Antenna's position is relative to `vehicle` here, even though its object-tree parent is the bay. |

The two trees deliberately disagree in the demo: `antenna` belongs to
`electronics_bay` in the object tree, but its position is measured relative to
`vehicle` in the TF tree. `satellite` belongs to `kick_stage` in the object
tree while its position edge also references `vehicle`.

## Anatomy of one snapshot

Each message on `/mviz/objects` is a **full snapshot**: one message carries
the object's state at one instant, and a new snapshot **updates** the
previous state of the same object id (field-by-field behavior below):

| Field | Meaning |
|---|---|
| `header.stamp` | snapshot time (absolute: epoch + t) |
| `id` | unique object id (used in reserved topic paths) |
| `label` | display name |
| `parent` | object-tree parent id, `""` = root — **not** the TF tree |
| `state` | `STATE_ACTIVE = 0` · `STATE_IDLE = 2` (proposed, see [Idle](#idle--alive-but-not-drawn)) · `STATE_DEACTIVATED = 1` |
| `position_kind` | `POSITION_NONE = 0` · `POSITION_EPHEMERIS = 1` · `POSITION_RELATIVE = 2` |
| `ephemeris` | absolute state (`EphemerisSample`) — filled when `position_kind = 1` |
| `relative` | local state (`RelativeState`) — filled when `position_kind = 2` |
| `has_geometry` + `geometry` | RViz-style `visualization_msgs/Marker` 3D representation |

### Snapshot vs a data-topic message

A snapshot **is** a topic message — on the reserved topic `/mviz/objects`.
The difference is the **semantics**, not the transport:

| | Data-topic message (e.g. `/telecom/link_quality`) | Object snapshot (`/mviz/objects`) |
|---|---|---|
| Carries | one measurement of one topic — a single sample `(t, v)` | the object's state at one instant — id, label, parent, state, position, geometry together |
| Series semantics | **accumulate**: every message adds one data point; the value at *t* comes from sampling rules (nearest sample, step/hold, [dark gaps](03-data-topics.md#dark-periods)) | **update**: every message updates the object's current state; the state at *t* is the result of all snapshots up to *t* — nothing is interpolated between snapshots |
| Answers | "what was this topic's value at time *t*?" | "what was this object's state at time *t*?" |
| Analogy | sensor readings in a time series | keyframes / save files — full state, updated wholesale |

```text
/telecom/link_quality (data topic)              /mviz/objects (snapshots)
t=0.0   Float64(-80.0)  → sample 1              t=0.0   Object(id="vehicle", label="Vehicle",
t=1.0   Float64(-75.0)  → sample 2                        state=ACTIVE, ephemeris={...},
t=2.0   Float64(-73.0)  → sample 3                        geometry=cylinder{...}
                                                          → born at t=0, drawn on the map
                                               t=481.0 Object(id="vehicle", state=DEACTIVATED)
                                                          → died at t=481: this snapshot updates
                                                            the state; no longer drawn

The topic series grows by accumulation (3 samples and counting).
The object has exactly ONE current state at any moment — each snapshot
updates it.
```

### How each field behaves across snapshots

| Field | Behavior |
|---|---|
| `header.stamp` | the snapshot's own time (absolute: epoch + t) |
| `state` | **per snapshot** — applies from this snapshot until the next; `DEACTIVATED` kills the object (`died`), a later `ACTIVE` revives it (reactivation clears `died`); an invalid value is a parse error and the previous state is kept |
| `position_kind` + `ephemeris`/`relative` | **per snapshot** — each positioned snapshot adds one position sample; contiguous runs sharing kind + reference frame form the position **segments** (see [Changing position kind and reference frame mid-recording](#changing-position-kind-and-reference-frame-mid-recording)); `POSITION_NONE` adds no sample |
| `label`, `parent` | **sticky** — updated only when the snapshot carries a non-empty value; an empty field means "unchanged" |
| `has_geometry` + `geometry` | **sticky** — updated only when `has_geometry = true`, persists otherwise; an unsupported marker type is a parse error and the geometry is ignored |

### Example: the life of one object in snapshots

```text
t=0     Object(id="vehicle", label="Vehicle", parent="",
              state=ACTIVE,
              ephemeris={position, velocity, orientation, frame=ECEF, ...},
              has_geometry=true, geometry=cylinder{scale, color})
        → born at t=0 · label/parent/geometry set · first position sample

t=100   Object(id="vehicle", state=ACTIVE, ephemeris={...new position...})
        → position update · label, parent and geometry UNCHANGED (sticky:
          this snapshot carries no label/parent and has_geometry=false)

t=152   Object(id="vehicle", label="Vehicle (spent)", state=ACTIVE,
              ephemeris={...})
        → rename: the non-empty label replaces the old one

t=481   Object(id="vehicle", state=DEACTIVATED)
        → died at t=481 · no longer drawn (this snapshot carries no position)

t=520   Object(id="vehicle", state=ACTIVE, ephemeris={...})
        → reactivation: died cleared · drawn again from t=520
```

Derived from this series by the reader: **born** = 0, **died** = 481
(cleared at 520, so the object ends alive), one position **segment** (all
samples share kind + frame), and the virtual topic
`/mviz/objects/vehicle/position` serving the position samples like any
data topic.

## Alive and dead: the state lifecycle

```mermaid
stateDiagram-v2
    [*] --> Active: first snapshot (object is born)
    Active --> Active: further ACTIVE snapshots (updates)
    Active --> Idle: snapshot with state = IDLE (proposed)
    Idle --> Idle: further IDLE snapshots
    Idle --> Active: later ACTIVE snapshot (back to full drawing)
    Active --> Deactivated: snapshot with state = DEACTIVATED
    Idle --> Deactivated: snapshot with state = DEACTIVATED
    Deactivated --> Active: later ACTIVE snapshot (reactivation clears "died")
    Deactivated --> [*]: end of recording
```

- **Born** = first snapshot; **died** = last deactivation.
- A deactivated object stops transmitting topics under its name; the app stops
  drawing it (its last position stays followable).
- Reactivation is allowed: a later `ACTIVE` snapshot clears the death.

### Idle — alive but not drawn

> **Specified in the format, implementation pending** — the `STATE_IDLE`
> constant, reader handling and app behavior described here are the agreed
> semantics; the code does not implement them yet.

An object can be **idle**: for a period of time it temporarily stops existing
*in the views*, but it **remains alive** and can be brought back to full
activity later. Idle is an **object state** — it belongs to the object, not
to any topic:

- **Alive, not dead**: idle periods do not affect **born**/**died** — only a
  `DEACTIVATED` snapshot kills an object. An idle object can return to
  `ACTIVE` with a later snapshot (no death, no rebirth).
- **Earthview**: an idle object is **not drawn** — no track/trajectory, no
  marker, no model, no label — **even if the object is real and its position
  topic is still connected and emitting**. The position data keeps existing
  in the recording; the object simply is not plotted while idle.
- **Lesser importance**: idle marks the object as present in the recording
  but de-emphasized (e.g. dimmed in the timeline) — exact presentation in
  the other views is an app-side follow-up.
- **Not topic silence**: idle is independent from a topic going **dark**
  ([Data topics](03-data-topics.md#dark-periods)) — dark means *a topic
  sends no messages*; idle means *an object is not drawn*. The two are
  separate declarations and can co-occur.

**Example — docking and travelling together.** A shuttle docks with a
mothership, travels with it to another celestial body, and decouples later.
During the joint trip the mothership dominates and the shuttle is idle:

```text
mothership:  •———————————————————————————•        ACTIVE the whole time
shuttle:     •——————•                •——————•        ACTIVE → IDLE → ACTIVE
             undock  dock            decoupling
             docked / travelling together → idle

earthview:   shuttle track drawn … then NOTHING while idle … drawn again
             (its position topic stays connected the whole time)
```

While docked, the shuttle's own topics may also go **dark** (it stops
emitting) — but that is a per-topic declaration, separate from the object's
idle state: the object-level effect is that the shuttle is not plotted,
regardless of what its topics do.

## Abstract vs real objects

| | Abstract object | Real object |
|---|---|---|
| `position_kind` | `POSITION_NONE` (0) | `POSITION_EPHEMERIS` (1) or `POSITION_RELATIVE` (2) |
| Position | none required | **required** — only the two missionviz position messages |
| On the map | never drawn | drawn while ACTIVE (track, marker, model, label); idle real objects are not drawn (see [Idle](#idle--alive-but-not-drawn)) |
| Geometry | none | optional marker |
| Examples | `telecom_net`, `electrical_grid` (aggregate/shared topic views) | `vehicle`, `booster`, `boat`, `electronics_bay`, `antenna` |

## Positions: only two messages are possible

| `position_kind` | Message | Meaning |
|---|---|---|
| `1 · EPHEMERIS` | `missionviz_msgs/EphemerisSample` | absolute Cartesian state (position/velocity/acceleration) **+ attitude** (`orientation` body frame relative to `frame`, `angular_velocity`, `covariance` — a full mirror of RelativeState's attitude fields) + frame, time system, center body |
| `2 · RELATIVE` | `missionviz_msgs/RelativeState` | local position/velocity/orientation in `reference_id`'s body frame — this edge is what builds the position/TF tree |
| `0 · NONE` | — | abstract object, no position |


## Geometry: the 3D representation

`has_geometry = true` + a `visualization_msgs/Marker` in `geometry`:

| Marker `type` | Meaning |
|---|---|
| `MESH_RESOURCE` (10) | `mesh_resource` is a **file address** (glTF/GLB render directly in the app; STL/DAE addresses are stored but need external conversion) |
| `CUBE` (1), `SPHERE` (2), `CYLINDER` (3), ... | basic geometry defined by `scale` (metres) and `color` (RGBA), plottable in RViz |

The marker also carries a `pose` (offset in the object's body frame) and
`scale`. The app renders primitives and glTF/GLB meshes, applying a display
exaggeration to the marker scale.

## Topic connections — the "network" membership

Which data topics belong to an object is **not** derived from topic paths.
Each object publishes time series of `TopicList` messages on its reserved
subtopic `/mviz/objects/<id>/topics`:

```mermaid
flowchart LR
    vehicle["vehicle"] --> altitude["/status/vehicle/altitude"]
    vehicle --> link["/telecom/link_quality"]
    vehicle --> mode["/status/vehicle/mode"]
    mc["mission_control<br/>(abstract)"] --> link
    mc --> mode
    booster["booster"] --> thrust["/propulsion/booster/thrust"]
```

- The list is a **time series** — membership can change over the recording.
- A topic path may appear in **several objects' lists** (here
  `/telecom/link_quality` and `/status/vehicle/mode` are shared between
  `vehicle` and `mission_control`).
- The app shows these as repeated timeline rows under each object.

### Subscription changes over time — the rules

Each `TopicList` message is a **full list** (a snapshot), never a delta, and
**every change of an object's subscriptions during the recording must be
recorded** as a new message at the change timestamp:

- The **active list at time `t`** is the latest message at or before `t`.
- **Before the first message** the object has no subscriptions.
- An **empty list** means the object has no subscriptions from that time on
  (e.g. a destroyed booster stops transmitting).
- Re-recording an **identical list** is redundant and not allowed; message
  times must be **non-decreasing**.

Example — the demo recording's booster (MECO-1 at 150 s, impact at 481 s):

| message time | full topic list (abridged) | meaning |
|---|---|---|
| `t = 0` | `/attitude/booster`, `/status/booster/speed`, `/propulsion/booster/thrust`, `/ephemeris/booster`, `/tf/booster` | initial subscriptions |
| `t = 150` | same **minus** `/propulsion/booster/thrust` | engine cutoff (MECO-1) |
| `t = 481` | `[]` (empty) | impact — telemetry ends |

```mermaid
flowchart LR
    subgraph bag["/mviz/objects/booster/topics — one full list per change"]
        m0["t=0<br/>5 topics"]
        m1["t=150<br/>4 topics (thrust removed)"]
        m2["t=481<br/>empty list"]
        m0 --> m1 --> m2
    end
    q100["query t=100"] -->|latest record ≤ t| m0
    q200["query t=200"] -->|latest record ≤ t| m1
    q500["query t=500"] -->|latest record ≤ t| m2
```

With the `missionviz` module these records are written with
`set_topics(t, *paths)` (complete list), `connect(t, *paths)` (add to the
active list) and `disconnect(t, *paths)` (remove from it); `topics_at(t)`
returns the active list at any time. The orchestrator rejects undeclared
topic paths, out-of-order records and identical consecutive lists — but it
**cannot know about changes you did not record**: recording every change is
the generator's responsibility.

## Virtual position topics — object position, served like any data topic

An object's position **lives inside its snapshots**: every `Object` message on
`/mviz/objects` embeds an `EphemerisSample` or `RelativeState`. But the globe,
the plots and the camera need position *as a topic* — a time series they can
window, decimate, plot and follow. Rather than forcing you to also publish a
separate position data topic (and keep two copies in sync), the **reader
derives one for you**:

```mermaid
flowchart LR
    subgraph file["In the .bag file"]
        snaps["/mviz/objects<br/>Object snapshots<br/>(each embeds a position)"]
    end
    subgraph reader["When reading (app server)"]
        extract["extract the embedded position<br/>of every snapshot"]
        cols["pack into columns — same layout<br/>as a real ephemeris / relative topic"]
        snaps --> extract --> cols
    end
    vt["/mviz/objects/&lt;id&gt;/position<br/><b>virtual topic</b> — not stored in the file"]
    cols --> vt
    api["same windowed topic endpoint<br/>(t0, t1, max_points) as real topics"]
    vt --> api
    api --> views["globe tracks & markers · 2D/3D plots ·<br/>camera follow · timeline 'obj' row"]
```

Concretely:

- **Same columns, same endpoint.** The derived series has exactly the column
  layout of a real `EphemerisSample` (or `RelativeState`) topic, and is served
  through the same `GET /api/topics/<path>` windowed/decimated read — the views
  cannot tell (and need not care) that it is derived.
- **Attitude rides along.** Since `EphemerisSample` carries `orientation`
  (body frame relative to `frame`), the virtual topic exposes the object's
  absolute attitude too — the globe **prefers this intrinsic attitude** over
  separate `/attitude/<id>` quaternion topics (frame semantics and the
  body-in-ENU composition are in [Time frames](05-time-frames-encoding.md)).
- **Snapshot rate, not telemetry rate.** The virtual topic has one sample per
  object snapshot (the demo writes snapshots on a 1 s grid). If you need
  denser position telemetry, publish a real data topic as well — see below.
- **Catalog entry.** The virtual topic is *not* in the flat `topics[]` list
  (it lives in the reserved `/mviz/` namespace). Instead the object's catalog
  entry carries `position_topic`, `position_type` (`ephemeris` /
  `relative_state`) and `position_t_start` / `position_t_end` — these
describe the **first** segment — plus **`position_segments[]`, one entry per
contiguous run** (see the next section). The app shows the first segment as
the object's **first timeline row**, badged `obj`, and prefers it for
the object's map position.
- **Abstract objects** (no position in any snapshot) get **no** virtual topic
  (`position_topic: null`) — there is nothing to put on the map.
- **Relative objects** get a virtual topic with `RelativeState` columns
  (local position + orientation + `reference_id`/`target_id`); the globe
  resolves them through the TF graph (parent pose ∘ relative transform) to
  draw them on the map.

## Changing position kind and reference frame mid-recording

An object's position description is **per snapshot**, not fixed for the whole
recording. A snapshot may carry an `EphemerisSample` (absolute) or a
`RelativeState` (local to a reference object), and the `RelativeState`
`reference_id` / `frame_id` may change from snapshot to snapshot. This is
**legal and supported** — a real mission does exactly this. Example: an ISS
refurbishment mission where a visiting vehicle

1. cruises on an **absolute ephemeris**,
2. switches to **relative positioning** for the approach, referenced to the
   station,
3. re-references to a **tug** when the tug takes over,
4. switches **back to absolute ephemeris** for the departure and deorbit.

### How the reader handles it — segments

The reader walks the snapshots in time order and groups them into
**segments**: maximal contiguous runs of snapshots that share the same
position description. Two snapshots belong to the same segment when their
position kind matches **and**, for relative positions, the `reference_id`,
`target_id`, `frame_type` and `frame_id` all match. (For ephemeris segments
the frame enum / `frame_id` may vary per sample inside a segment — the frame
conversion is applied per sample downstream.)

Each segment gets its **own virtual topic**:

| segment | virtual topic | served as |
|---|---|---|
| 1 (first) | `/mviz/objects/<id>/position` | the segment's message type |
| 2 | `/mviz/objects/<id>/position/2` | the segment's message type |
| 3 | `/mviz/objects/<id>/position/3` | … |

So the ISS example above yields four segment topics: `.../position`
(EphemerisSample), `.../position/2` (RelativeState, reference `station`),
`.../position/3` (RelativeState, reference `tug`), `.../position/4`
(EphemerisSample). **Every snapshot is served** — no sample is dropped and no
parse error is raised for a kind or reference change.

The catalog object entry carries:

- `position_segments[]` — one entry per segment:
  `{t0, t1, kind, topic, label}` plus, for relative segments, `reference_id`,
  `target_id`, `frame_id`, `frame_type`; for ephemeris segments, `frame`,
  `frame_id`. `label` is `"position"` for the first segment, otherwise
  `"position · relative to <ref>"` or `"position #n"`.
- `position_topic` / `position_type` / `position_t_start` / `position_t_end` —
  the **single-value fields describe the first segment** (kept so
  single-segment objects — the common case — look exactly as before).

Single-segment objects are completely unaffected: one virtual topic, one
segment entry, byte-identical behavior.

### What the app does with segments

- The timeline shows **one intrinsic `obj` row per segment** (each with its
  own lifetime line), so you can see when the object was absolute vs.
  relative and to whom.
- The globe builds the object's track **segment by segment**: ephemeris
  segments are drawn from their own series (with per-sample frame
  conversion); relative segments are composed through the functional TF graph
  (parent pose ∘ relative transform) using the segment's own reference.
- At the playhead the app follows the **active segment**: before the first
  segment the first one applies, after the last one the last one, inside a
  gap the previous one (the same freeze/clamp convention as position
  sampling). Camera follow/attach clamp to the overall positioned window
  `[first t0, last t1]`, so following survives playback past a dead object's
  last sample.
- The TF graph prefers **in-window** relative edges (whose topic window
  contains the evaluation time); out-of-window edges only contribute as a
  freeze fallback (nearest window first) and never override an available
  absolute attitude.

### Generating a kind-switching recording

With the `missionviz` module you simply give each snapshot the position it
has at that time — the orchestrator and writer record them as they are, and
the reader segments them on load:

```python
from missionviz import Recording, MissionObject, EphemerisPosition, RelativePosition

rec = Recording("iss-refurbishment", "2026-01-01T00:00:00Z", 100.0)

station = MissionObject("station", "Station")
station.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0), object_id="station"))
rec.add_object(station)

tug = MissionObject("tug", "Tug")
tug.add_snapshot(0.0, position=EphemerisPosition((6.45e6, 0.0, 0.0), object_id="tug"))
rec.add_object(tug)

vv = MissionObject("visiting_vehicle", "Visiting vehicle")
# absolute cruise -> relative approach -> re-reference to the tug -> absolute departure
vv.add_snapshot(0.0,  position=EphemerisPosition((6.5e6, 0.0, 0.0), object_id="visiting_vehicle"))
vv.add_snapshot(40.0, position=RelativePosition("station", "visiting_vehicle", (0.0, 0.0, 100.0)))
vv.add_snapshot(60.0, position=RelativePosition("station", "visiting_vehicle", (0.0, 0.0, 10.0)))
vv.add_snapshot(70.0, position=RelativePosition("tug", "visiting_vehicle", (0.0, 0.0, 5.0)))
vv.add_snapshot(90.0, position=EphemerisPosition((6.6e6, 0.0, 0.0), object_id="visiting_vehicle"))
rec.add_object(vv)

rec.generate("iss-refurbishment.bag")   # rules policed -> .bag written atomically
```

Reading that bag back gives `visiting_vehicle` four `position_segments`
(ephemeris → relative-to-station → relative-to-tug → ephemeris) with virtual
topics `.../position`, `.../position/2`, `.../position/3`, `.../position/4`.
See [Generating with the module](08-generating-with-the-module.md) for the
full API.

### Virtual position topic vs. a real `/ephemeris/...` data topic

The two are independent and may coexist:

| | `/mviz/objects/<id>/position` (virtual) | `/ephemeris/<id>` (real data topic) |
|---|---|---|
| Stored in the file | **no** — derived from snapshots on read | yes, ordinary ROS messages |
| Sample rate | snapshot rate | whatever you publish |
| Namespace | reserved `/mviz/` (can never collide with your data) | your own structure |
| Role | **the object's position** — globe, follow, `obj` row | just another plottable telemetry topic |
| Must you write it? | never — it exists automatically for every positioned object | optional |

So: the snapshot position is the **single source of truth** for where the
object is; a real ephemeris topic is optional extra telemetry you may plot
alongside it.
