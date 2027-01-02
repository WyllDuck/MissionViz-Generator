# 2 · Objects

Objects are the actors of a recording: vehicles, boats, subsystems — and
abstract concepts like a telecom network. They are **not** declared in the
catalog; they are defined by a **time series of snapshots** on the
reserved topic `/mviz/objects` (one `missionviz_msgs/Object` message per
object **state change**).

Position lives **outside** the Object messages: it is stored as **TF
topics** under `/mviz/tf/` — **all the frames of the recording**, the
things used to place stuff on the map. A **real object** is declared by
attaching a **main TF** to it (generated topic `/mviz/tf/<id>`, linked by
a **time-varying address reference** on `/mviz/objects/<id>/tf`); extra
frames — sensors, attachment points, sub-frames — are **sub-TFs**
(generated topics `/mviz/tf/<name>` with **no object of their own**,
connected to an object through its **topics list**). Object messages are
written **only on change** (born, label, parent, state, geometry) — every
position sample lives in the stored TF topic instead, which keeps the bag
small. The Python API is unchanged: you still give each snapshot the
position it has at that time, at any rate.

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
    subgraph tf_tree["TF TREE — all frames: RelativeState reference_id → target_id"]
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
| **TF tree** | `RelativeState.reference_id` → `target_id` edges — **all frames of the recording**: main TFs (one per real object) and sub-TFs (frames with no object) | Where things actually are: a relative position is measured **in the reference frame's body frame**. Antenna's position is relative to `vehicle` here, even though its object-tree parent is the bay. |

The two trees deliberately disagree in the demo: `antenna` belongs to
`electronics_bay` in the object tree, but its position is measured relative to
`vehicle` in the TF tree. `satellite` belongs to `kick_stage` in the object
tree while its position edge also references `vehicle`. Sub-TF frames (see
[TFs](#tfs-all-the-frames-of-the-recording)) join the TF tree as additional
frames — referenced by name, with no object of their own.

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
| `state` | `STATE_ACTIVE = 0` · `STATE_DEACTIVATED = 1` · `STATE_IDLE = 2` (alive but not drawn — see [Idle](#idle--alive-but-not-drawn)) |
| `has_geometry` + `geometry` | RViz-style `visualization_msgs/Marker` 3D representation |
| position | **not in the message** — stored as TF topics under `/mviz/tf/` (the object's **main TF** at `/mviz/tf/<id>`, linked by address; see [TF topics](#tf-topics-stored-declared-linked-by-address)) |

### Snapshot vs a data-topic message

A snapshot **is** a topic message — on the reserved topic `/mviz/objects`.
The difference is the **semantics**, not the transport:

| | Data-topic message (e.g. `/telecom/link_quality`) | Object snapshot (`/mviz/objects`) |
|---|---|---|
| Carries | one measurement of one topic — a single sample `(t, v)` | the object's state at one instant — id, label, parent, state, geometry together (position lives in its stored topic, see below) |
| Series semantics | **accumulate**: every message adds one data point; the value at *t* comes from sampling rules (nearest sample, step/hold, [dark gaps](03-data-topics.md#dark-periods)) | **update**: every message updates the object's current state; the state at *t* is the result of all snapshots up to *t* — nothing is interpolated between snapshots |
| Answers | "what was this topic's value at time *t*?" | "what was this object's state at time *t*?" |
| Analogy | sensor readings in a time series | keyframes / save files — full state, updated wholesale |

```text
/telecom/link_quality (data topic)              /mviz/objects (snapshots)
t=0.0   Float64(-80.0)  → sample 1              t=0.0   Object(id="vehicle", label="Vehicle",
t=1.0   Float64(-75.0)  → sample 2                        state=ACTIVE, geometry=cylinder{...}
t=2.0   Float64(-73.0)  → sample 3                        → born at t=0, drawn on the map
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
| `label`, `parent` | **sticky** — updated only when the snapshot carries a non-empty value; an empty field means "unchanged" |
| `has_geometry` + `geometry` | **sticky** — updated only when `has_geometry = true`, persists otherwise; an unsupported marker type is a parse error and the geometry is ignored |
| write frequency | **on change only** — an Object message is written when a non-position field changes (born, label, parent, state, geometry); position-only updates produce no Object message — their samples go to the stored main-TF topic |

### Example: the life of one object

The Python API is unchanged — you still give each snapshot the position it
has at that time, at any rate. What changes is **what lands in the bag**:
Object messages only on change, position samples in the stored topic.

```text
You call (module API, any rate)          Written to the .bag
──────────────────────────────────       ────────────────────────────────────────────
add_snapshot(0.0, label="Vehicle",       Object(id="vehicle", label="Vehicle",
  state=ACTIVE,                            state=ACTIVE, geometry=cylinder{...})
  position=EphemerisPosition(...),       → born at t=0
  geometry=Cylinder(...))
                                         topic /mviz/tf/vehicle ← sample t=0
                                         link /mviz/objects/vehicle/tf
                                           → "/mviz/tf/vehicle"

add_snapshot(100.0, position=...)        (no Object message — only position changed)
                                         topic /mviz/tf/vehicle ← sample t=100

add_snapshot(152.0, label="Vehicle       Object(id="vehicle", label="Vehicle (spent)",
  (spent)", position=...)                  state=ACTIVE)
                                         → rename · topic ← sample t=152

add_snapshot(481.0, state=DEACTIVATED)   Object(id="vehicle", state=DEACTIVATED)
                                         → died at t=481 · no longer drawn

add_snapshot(520.0, state=ACTIVE,        Object(id="vehicle", state=ACTIVE)
  position=...)                          → reactivation: died cleared
                                         topic ← sample t=520
```

Derived from the bag by the reader: **born** = 0, **died** = 481 (cleared at
520, so the object ends alive), and the position series from the stored
main-TF topic `/mviz/tf/vehicle` (one segment while kind + frame stay
constant), served like any data topic.

## Alive and dead: the state lifecycle

```mermaid
stateDiagram-v2
    [*] --> Active: first snapshot (object is born)
    Active --> Active: further ACTIVE snapshots (updates)
    Active --> Idle: snapshot with state = IDLE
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

An object can be **idle**: for a period of time it temporarily stops existing
*in the views*, but it **remains alive** and can be brought back to full
activity later. Idle is an **object state** — it belongs to the object, not
to any topic:

- **Alive, not dead**: idle periods do not affect **born**/**died** — only a
  `DEACTIVATED` snapshot kills an object. An idle object can return to
  `ACTIVE` with a later snapshot (no death, no rebirth).
- **Earthview**: an idle object is **not drawn** — no track/trajectory, no
  marker, no model, no label — **even if the object is real and its main TF
  topic is still connected and emitting**. The position data keeps existing
  in the recording; the object simply is not plotted while idle.
- **Lesser importance**: idle marks the object as present in the recording
  but de-emphasized (e.g. dimmed in the timeline) — exact presentation in
  the other views is an app-side follow-up.
- **Catalog**: the reader exposes the idle periods on each object entry as
  `idle: [[t1, t2], ...]` (key present only when non-empty); an idle period
  starts at an `IDLE` snapshot and ends at the next `ACTIVE`/`DEACTIVATED`
  snapshot (or at the recording end). The app hides the object's globe
  entities and dims its timeline row while the playhead is inside a period.
- **API**: in the `missionviz` module the snapshot `state` is **sticky**
  like `label`/`parent` — `add_snapshot(t, position=...)` without a `state`
  inherits the previous snapshot's state, so position-only updates during
  an idle period do not accidentally reactivate the object. Pass
  `state=State.IDLE` / `State.ACTIVE` / `State.DEACTIVATED` explicitly to
  change it.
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
             (its main TF topic stays connected the whole time)
```

While docked, the shuttle's own topics may also go **dark** (it stops
emitting) — but that is a per-topic declaration, separate from the object's
idle state: the object-level effect is that the shuttle is not plotted,
regardless of what its topics do.

## Abstract vs real objects

| | Abstract object | Real object |
|---|---|---|
| Main TF | none — one **empty-address** TF link record at born marks "no main TF" | **required** — a time-varying address reference to the generated main-TF topic(s) under `/mviz/tf/<id>`; attaching a main TF is what declares a real object |
| TF messages | — | only the two missionviz position messages (`EphemerisSample` / `RelativeState`) |
| Sub-TFs | may connect sub-TF frames via its topics list | may connect sub-TF frames via its topics list (sensors, attachment points, …) |
| On the map | never drawn | drawn while ACTIVE (track, marker, model, label); idle real objects are not drawn (see [Idle](#idle--alive-but-not-drawn)) |
| Geometry | none | optional marker |
| Examples | `telecom_net`, `electrical_grid` (aggregate/shared topic views) | `vehicle`, `booster`, `boat`, `electronics_bay`, `antenna` |

## TF messages: only two types are possible

TF series (main TFs and sub-TFs alike) are stored as **generated topics**
(see [TF topics](#tf-topics-stored-declared-linked-by-address)); each
stored topic has one fixed message type — only the two missionviz
position messages are possible:

| Message | Meaning |
|---|---|
| `missionviz_msgs/EphemerisSample` | absolute Cartesian state (position/velocity/acceleration) **+ attitude** (`orientation` body frame relative to `frame`, `angular_velocity`, `covariance` — a full mirror of RelativeState's attitude fields) + frame, time system, center body |
| `missionviz_msgs/RelativeState` | local position/velocity/orientation in `reference_id`'s body frame — this edge is what builds the position/TF tree |

Abstract objects carry one empty-address link record (marking "no main
TF") and no TF topic.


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

## TFs: all the frames of the recording

Everything that places something on the map is a **TF** — a frame with a
position description. All TFs live under the reserved `/mviz/tf/`
namespace, stored as **generated topics** (declared in `/mviz/meta` with
full `TopicInfo`). There are two kinds:

| | Main TF | Sub-TF |
|---|---|---|
| What it is | the frame of a **real object** — attaching one is what declares the object as real | a frame with **no object of its own** — a sensor, an attachment point, a sub-frame placed on an object |
| Address | `/mviz/tf/<id>` (`<id>` = the object id), `/2`, `/3`, … per segment | `/mviz/tf/<name>` (**global namespace — no object id**), `/2`, `/3`, … per segment |
| Linked by | **TFRef records** on `/mviz/objects/<id>/tf` | the object's **topics list** (`/mviz/objects/<id>/topics`) — an ordinary connection |
| Owner | exactly one object (its main TF) | connected to one or several objects; **cannot be any object's main TF** |
| On the map | the object itself (track, marker, model, label) | a small **frame marker + name label** at the frame origin, resolved through the TF graph; hidden while the parent object is idle or dead |
| Module API | `add_snapshot(t, position=...)` | `add_tf(name, samples, ...)` |

```mermaid
flowchart TB
    subgraph objs["Objects"]
        vehicle["vehicle (real)"]
        shield["heatshield (real)"]
    end
    subgraph tfs["TFs — /mviz/tf/ — all frames of the recording"]
        mtf_v["/mviz/tf/vehicle<br/>main TF"]
        mtf_s["/mviz/tf/heatshield<br/>main TF"]
        sub1["/mviz/tf/temp_sensor<br/>sub-TF"]
        sub2["/mviz/tf/pressure_sensor<br/>sub-TF"]
    end
    vehicle -->|TFRef link| mtf_v
    shield -->|TFRef link| mtf_s
    shield -->|topics list| sub1
    shield -->|topics list| sub2
    mtf_s -->|"relative to"| mtf_v
    sub1 -->|"relative to"| mtf_s
    sub2 -->|"relative to"| mtf_s
```

- **Real object = object with a main TF.** An object with no main TF is
  **abstract** (never drawn on the map) — its TF link record carries an
  empty address `""`.
- **Objects can have multiple TFs**: exactly one main TF plus any number
  of sub-TFs connected through the topics list. The object **tree**
  (`parent`/child) still works between objects, independently of the TF
  tree.
- **Abstract objects can connect sub-TFs too** — a sub-TF connection is
  an ordinary topics-list entry, not a main-TF link.
- **Sub-TFs join the TF tree as frames**: a sub-TF's `RelativePosition`
  may reference an object id **or another sub-TF name** (`reference_id`),
  and its `target_id` is the sub-TF name itself — frames can be stacked
  (sensor on a bracket on a heatshield).
- **Segmentation applies to sub-TFs too**: if a sub-TF's position
  description changes mid-recording, it is stored as one topic per
  segment (`/mviz/tf/<name>`, `/mviz/tf/<name>/2`, …), exactly like a
  main TF.
- **User errors are reported, never corrected**: connecting another
  object's main TF through a topics list is a parse error (the connection
  is ignored); a generated TF topic that is neither main-linked nor
  connected as a sub-TF is reported and ignored; sub-TF names must be
  non-empty, contain no `/`, not be all digits, not collide with an
  object id, and be unique across the whole recording (the `/mviz/tf/`
  namespace is global) — the orchestrator's `TFRule` polices this at
  `generate()` time.

### Worked example — sensors on an ejected heatshield

A heatshield is a **real object** attached to a vehicle (its main TF is
relative to the vehicle). Two sensors — temperature and pressure — are
**sub-TFs** placed on the heatshield, each with its own frame. Mid-recording
the heatshield is **ejected**: its main TF switches from relative (to the
vehicle) to absolute (ephemeris), and it deactivates at impact.

```python
from missionviz import (Recording, MissionObject, DataTopic,
                        EphemerisPosition, RelativePosition, State)

rec = Recording("heatshield-ejection", "2026-01-01T00:00:00Z", 600.0)

vehicle = MissionObject("vehicle", "Vehicle")
vehicle.add_snapshot(0.0, position=EphemerisPosition((6.4e6, 0.0, 0.0),
                                                    object_id="vehicle"))
rec.add_object(vehicle)

shield = MissionObject("heatshield", "Heatshield", parent="vehicle")
# main TF: relative to the vehicle while attached ...
shield.add_snapshot(0.0, position=RelativePosition("vehicle", "heatshield",
                                                   (0.0, 0.0, 2.0)))
# ... absolute after ejection (new segment -> /mviz/tf/heatshield/2)
shield.add_snapshot(300.0, position=EphemerisPosition((6.41e6, 0.0, 0.0),
                                                     object_id="heatshield"))
shield.add_snapshot(480.0, state=State.DEACTIVATED)   # impact
rec.add_object(shield)

# sub-TFs: frames with no object of their own, connected via the topics list
shield.add_tf("temp_sensor", RelativePosition("heatshield", "temp_sensor",
                                              (0.5, 0.0, 0.0)))
shield.add_tf("pressure_sensor",
              [(0.0, RelativePosition("heatshield", "pressure_sensor",
                                      (0.0, 0.5, 0.0))),
               (300.0, RelativePosition("heatshield", "pressure_sensor",
                                        (0.0, 0.6, 0.0)))],
              t_start=0.0, t_end=480.0)

# an ordinary measurement topic, connected like any data topic
rec.add_topic(DataTopic("/sensors/heatshield/temperature", "scalar",
                        {"t": [0.0, 300.0], "v": [20.0, 1500.0]}))
shield.connect(0.0, "/sensors/heatshield/temperature")

rec.generate("heatshield-ejection.bag")   # rules policed -> .bag written
```

What lands in the bag:

```text
/mviz/tf/vehicle                 main TF of vehicle (EphemerisSample)
/mviz/tf/heatshield              main TF segment 1 — relative to vehicle
/mviz/tf/heatshield/2            main TF segment 2 — absolute after ejection
/mviz/tf/temp_sensor             sub-TF (RelativeState, target temp_sensor)
/mviz/tf/pressure_sensor         sub-TF (RelativeState, target pressure_sensor)
/mviz/objects/heatshield/tf      TFRef links -> heatshield, then heatshield/2
/mviz/objects/heatshield/topics  TopicList: temp_sensor + pressure_sensor
                                 + /sensors/heatshield/temperature
```

On the map: the heatshield is drawn as a real object (track, marker,
label); the two sensors appear as small frame markers with name labels at
their frame origins, moving with the heatshield through the TF graph —
and disappearing with it while it is idle or deactivated. The catalog
marks each generated topic `"tf": "main" | "sub"` and lists the object's
sub-TFs in its entry (`sub_tfs: [{path, name}, ...]`).

## TF topics: stored, declared, linked by address

An object's position **does not live inside its snapshots**. You still
give each snapshot the position it has at that time (Python API unchanged),
but at `generate()` time the module **extracts** the position series and
**stores it as real TF topics** in the bag (main TFs from snapshots,
sub-TFs from `add_tf`):

```mermaid
flowchart LR
    subgraph api["You — Python API, unchanged"]
        snaps["add_snapshot(t, position=...) at any rate"]
    end
    subgraph gen["At generate() time — the module"]
        extract["extract position samples + split into segments"]
        store["store one topic per segment + TopicInfo in /mviz/meta"]
        link["write TFRef link records on /mviz/objects/<id>/tf"]
        objs["write Object messages only on change"]
        snaps --> extract --> store
        extract --> link
        snaps --> objs
    end
    subgraph file["In the .bag file — all stored, nothing derived on read"]
        topic["/mviz/tf/<id> or <name> — EphemerisSample or RelativeState series"]
        meta2["/mviz/meta TopicInfo — units, frame, window, dark, ..."]
        link2["link series → topic address"]
    end
    store --> topic
    store --> meta2
    link --> link2
    topic --> api2["same windowed topic endpoint as any data topic"]
    api2 --> views["globe tracks & markers · plots · camera follow · timeline obj row"]
```

- **Stored, not derived.** A TF topic is an ordinary stored topic with
  its own messages — the reader serves it through the same
  `GET /api/topics/<path>` windowed/decimated read as any data topic.
  Nothing is computed on the fly.
- **Declared.** Each generated topic gets a full `TopicInfo` entry in
  `/mviz/meta` (units, frame, `t_start`/`t_end`, and applicable `dark`,
  `interp`, `max_points`) — position carries the same metadata as any
  other topic.
- **Deterministic addresses.** `/mviz/tf/<id>` (main TF) or
  `/mviz/tf/<name>` (sub-TF) for the first segment, `/2`, `/3`, … for
  later ones — derived from the object id / sub-TF name, so read→write
  round-trips stay byte-identical and regenerations are stable.
- **Linked by address.** A main TF is linked by a **time-varying
  reference** on the object's reserved subtopic `/mviz/objects/<id>/tf`
  (same full-record-at-change-time pattern as connections): each record
  points at the active main-TF topic address; `""` means no main TF from
  that time on. Every object writes **at least one** TFRef record — an
  empty address for abstract objects — which also anchors the object's
  order in the recording. A sub-TF is linked by an ordinary **topics-list
  connection** instead (see [TFs](#tfs-all-the-frames-of-the-recording)).
- **Object messages only on change.** Snapshots are written when a
  non-position field changes (born, label, parent, state, geometry) —
  position-only updates produce no Object message; their samples go to the
  stored topic. This is what shrinks the bag: the Object overhead (label,
  parent, geometry marker, state) is no longer repeated at position rate.
- **Position rate is independent.** Since position lives in its own topic,
  you can give position at any rate independently of how often the object
  state changes.
- **Attitude rides along.** `EphemerisSample` carries `orientation`, so the
  stored topic exposes the object's absolute attitude too — the globe
  prefers this intrinsic attitude (frame semantics in
  [Time frames](05-time-frames-encoding.md)).
- **Abstract objects** get no TF topic; their single empty-address TFRef
  record marks "no main TF".
- **Relative objects** get a `RelativeState` topic; the globe resolves them
  through the TF graph (parent pose ∘ relative transform).
- **Not "virtual".** The term *virtual topic* is reserved for a future
  feature — topics computed on the fly from other topics via macros (see
  [Anatomy](01-anatomy-of-a-recording.md#terminology-note-virtual-topics-are-reserved-for-macro-topics)).
  TF topics are stored in the file.

## Changing position kind and reference frame mid-recording

The position you give each snapshot is **per snapshot**, not fixed for the
whole recording. A snapshot's position may be absolute (`EphemerisPosition`)
or relative (`RelativePosition`, local to a reference object), and the
`reference_id` / `frame_id` may change from snapshot to snapshot. This is
**legal and supported** — a real mission does exactly this. Example: an ISS
refurbishment mission where a visiting vehicle

1. cruises on an **absolute ephemeris**,
2. switches to **relative positioning** for the approach, referenced to the
   station,
3. re-references to a **tug** when the tug takes over,
4. switches **back to absolute ephemeris** for the departure and deorbit.

### How the module handles it at generate() time — segments

At `generate()` the module walks the position samples in time order and
groups them into **segments**: maximal contiguous runs that share the same
position description. Two samples belong to the same segment when their
position kind matches **and**, for relative positions, the `reference_id`,
`target_id`, `frame_type` and `frame_id` all match. (For ephemeris segments
the frame enum / `frame_id` may vary per sample inside a segment — the frame
conversion is applied per sample downstream.)

Each segment is stored as **its own topic** with a deterministic address
(shown for a main TF; sub-TFs segment identically under `/mviz/tf/<name>`):

| segment | stored topic | message type |
|---|---|---|
| 1 (first) | `/mviz/tf/<id>` | the segment's position message |
| 2 | `/mviz/tf/<id>/2` | the segment's position message |
| 3 | `/mviz/tf/<id>/3` | … |

…and the link series on `/mviz/objects/<id>/tf` gets a record at each
switch time pointing at the new topic address. So the ISS example above
yields four stored topics: `/mviz/tf/visiting_vehicle`
(EphemerisSample), `.../2` (RelativeState, reference `station`), `.../3`
(RelativeState, reference `tug`), `.../4` (EphemerisSample) — plus the link
records. **Every sample is stored** — no sample is dropped and no parse
error is raised for a kind or reference change.

The catalog carries the generated topics in the flat `topics[]` list (with
their full `TopicInfo`) and the object's link series in its entry
(`tf_refs[]`, one `{t, topic}` record per change) — the app follows
the active record at the playhead.

### What the app does with segments

- The timeline shows **one intrinsic `obj` row per segment** (each with its
  own lifetime line), so you can see when the object was absolute vs.
  relative and to whom.
- The globe builds the object's track **segment by segment**: ephemeris
  segments are drawn from their own series (with per-sample frame
  conversion); relative segments are composed through the functional TF graph
  (parent pose ∘ relative transform) using the segment's own reference.
- At the playhead the app follows the **active link record** (segment):
  before the first record the first one applies, after the last one the
  last one, inside a gap the previous one (the same freeze/clamp
  convention as position sampling). Camera follow/attach clamp to the overall positioned window
  `[first t0, last t1]`, so following survives playback past a dead object's
  last sample.
- The TF graph prefers **in-window** relative edges (whose topic window
  contains the evaluation time); out-of-window edges only contribute as a
  freeze fallback (nearest window first) and never override an available
  absolute attitude.

### Generating a kind-switching recording

With the `missionviz` module you simply give each snapshot the position it
has at that time — at `generate()` the module segments the samples, stores
one topic per segment and writes the link records:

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

Reading that bag back gives `visiting_vehicle` four stored main-TF topics
(ephemeris → relative-to-station → relative-to-tug → ephemeris) at
`/mviz/tf/visiting_vehicle`, `.../2`, `.../3`, `.../4`, with the link
series pointing at them. See
[Generating with the module](08-generating-with-the-module.md) for the full
API.

### Generated TF topic vs. a user `/ephemeris/...` data topic

The two are independent and may coexist:

| | `/mviz/tf/<id>` (generated) | `/ephemeris/<id>` (user data topic) |
|---|---|---|
| Stored in the file | yes — written by the module at `generate()` | yes, ordinary ROS messages |
| Sample rate | the rate you give position via the API | whatever you publish |
| Namespace | reserved `/mviz/tf/` (system-generated) | your own structure |
| Declared in `/mviz/meta` | yes, full `TopicInfo` | yes, full `TopicInfo` |
| Role | **the object's main TF** (or a sub-TF frame) — globe, follow, `obj` row | just another plottable telemetry topic |
| Must you write it? | never — generated automatically for every positioned object / `add_tf` call | optional |

So: the generated main-TF topic is the **single source of truth** for
where the object is; a user ephemeris topic is optional extra telemetry
you may plot alongside it.
