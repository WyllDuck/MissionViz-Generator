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

Each message on `/mviz/objects` is a **full snapshot** — a new snapshot
replaces the previous state of the same object id:

| Field | Meaning |
|---|---|
| `header.stamp` | snapshot time (absolute: epoch + t) |
| `id` | unique object id (used in reserved topic paths) |
| `label` | display name |
| `parent` | object-tree parent id, `""` = root — **not** the TF tree |
| `state` | `STATE_ACTIVE = 0` / `STATE_DEACTIVATED = 1` |
| `position_kind` | `POSITION_NONE = 0` · `POSITION_EPHEMERIS = 1` · `POSITION_RELATIVE = 2` |
| `ephemeris` | absolute state (`EphemerisSample`) — filled when `position_kind = 1` |
| `relative` | local state (`RelativeState`) — filled when `position_kind = 2` |
| `has_geometry` + `geometry` | RViz-style `visualization_msgs/Marker` 3D representation |

## Alive and dead: the state lifecycle

```mermaid
stateDiagram-v2
    [*] --> Active: first snapshot (object is born)
    Active --> Active: further ACTIVE snapshots (updates)
    Active --> Deactivated: snapshot with state = DEACTIVATED
    Deactivated --> Active: later ACTIVE snapshot (reactivation clears "died")
    Deactivated --> [*]: end of recording
```

- **Born** = first snapshot; **died** = last deactivation.
- A deactivated object stops transmitting topics under its name; the app stops
  drawing it (its last position stays followable).
- Reactivation is allowed: a later `ACTIVE` snapshot clears the death.

## Abstract vs real objects

| | Abstract object | Real object |
|---|---|---|
| `position_kind` | `POSITION_NONE` (0) | `POSITION_EPHEMERIS` (1) or `POSITION_RELATIVE` (2) |
| Position | none required | **required** — only the two missionviz position messages, never `NavSatFix` |
| On the map | never drawn | drawn (track, marker, model, label) |
| Geometry | none | optional marker |
| Examples | `telecom_net`, `electrical_grid` (aggregate/shared topic views) | `vehicle`, `booster`, `boat`, `electronics_bay`, `antenna` |

## Positions: only two messages are possible

| `position_kind` | Message | Meaning |
|---|---|---|
| `1 · EPHEMERIS` | `missionviz_msgs/EphemerisSample` | absolute Cartesian state (position/velocity/acceleration + frame, time system, center body) |
| `2 · RELATIVE` | `missionviz_msgs/RelativeState` | local position/velocity/orientation in `reference_id`'s body frame — this edge is what builds the position/TF tree |
| `0 · NONE` | — | abstract object, no position |

`sensor_msgs/NavSatFix` exists only as a **legacy data topic** kind — it is
never an object's position.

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

## Virtual position topics

The reader additionally serves each positioned object's snapshot position as a
**virtual topic** at `/mviz/objects/<id>/position` — same column layout as a
real ephemeris/relative topic — so the globe and plots consume object position
like any other topic. These virtual topics are *not stored in the file*; they
are derived from the snapshots when reading.
