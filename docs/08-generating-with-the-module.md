# 8 · Generating a recording with the `missionviz` module

The **`missionviz` Python module** (this repository) is the user-facing way to
produce a recording — and to read one back. You define the data with classes,
call `generate()`, and the module polices the format rules and writes the
`.bag` file. The reverse direction is just as easy: `read_bag()` /
`Recording.from_bag()` parse an existing `.bag` back into the same classes, so
you can inspect, modify and re-generate it.

```mermaid
flowchart LR
    subgraph write["Writing — rec.generate()"]
        direction TB
        model["1 · Define the data<br/>Recording · MissionObject · DataTopic<br/>Event · Segment · Position · Geometry"]
        rules["2 · Orchestrator polices the rules<br/>fail fast: one report with all<br/>violations, nothing written"]
        tr["3 · Translator writes the .bag<br/>atomic publish: temp file + rename"]
        model --> rules --> tr
    end
    subgraph read["Reading back — import"]
        direction TB
        rb["read_bag() → recording dict<br/>Recording.from_bag() → model objects"]
        treat["inspect · modify · treat<br/>the information"]
        rb --> treat
    end
    bag[(".bag file<br/>one recording")]
    tr -->|"writes"| bag
    bag -->|"reads"| rb
    treat -->|"generate() again"| tr
```

## Define the data (the model classes)

| Class | What it is |
|---|---|
| `Recording(name, epoch, duration_s)` | the whole recording; `add_event` / `add_event_at` (absolute time) / `add_segment` / `add_topic` / `add_object`, then `generate(path)` |
| `MissionObject(id, label, parent)` | an object: `add_snapshot(t, position, geometry, state, ...)` builds its time series (position becomes the object's **main TF**); `add_tf(name, samples, ...)` declares a **sub-TF** frame with no object of its own (sensor, attachment point — connected via the topics list); `set_topics` / `connect` / `disconnect` record its **time-varying topic subscriptions** |
| `DataTopic(path, kind, series, ...)` | a free-form data topic under its own structure; `kind` selects the message type (see [Data topics](03-data-topics.md)) |
| `Event(t, name, kind, position, shape, color)` / `Segment(name, t_start, t_end)` | timeline markers; `shape`/`color` style the marker and must be consistent per kind group (`EventStyleRule`) — see [Events and segments](04-events-and-segments.md) |
| `EphemerisPosition(...)` / `RelativePosition(...)` | the only two possible positions — absolute or relative (see [Objects](02-objects.md)). Each snapshot takes the position it has **at that time**: switching between them mid-recording (and changing a relative position's `reference_id`) is legal — at `generate()` the module splits the position into per-segment **stored** topics under `/mviz/tf/<id>` and writes the link records (see [Changing position kind and reference frame mid-recording](02-objects.md#changing-position-kind-and-reference-frame-mid-recording)) |
| `PrimitiveGeometry(...)` / `MeshGeometry(...)` | RViz-style marker geometry: cube/sphere/cylinder/... primitives or a mesh file address |
| `State.ACTIVE` / `State.DEACTIVATED` / `State.IDLE` | object alive/dead/idle state on a snapshot — **sticky**: omitting `state` in `add_snapshot` inherits the previous snapshot's state (ACTIVE for the first), so position-only updates never change it accidentally; IDLE = alive but not drawn (see [Objects](02-objects.md#idle--alive-but-not-drawn)) |

## A complete example

```python
from missionviz import (Recording, MissionObject, DataTopic, Event, Segment,
                        EphemerisPosition, PrimitiveGeometry)

rec = Recording("my-launch", "2026-03-01T14:00:00Z", 600.0)
rec.add_segment(Segment("Ascent", 0.0, 152.0))
rec.add_event(Event(0.0, "liftoff", "milestone"))

t = [0.0, 1.0, 2.0]
rec.add_topic(DataTopic("/status/vehicle/altitude", "scalar",
                        {"t": t, "v": [0.0, 100.0, 400.0]},
                        name="altitude", units="m"))

vehicle = MissionObject("vehicle", "Launch vehicle")
vehicle.add_snapshot(0.0,
                     position=EphemerisPosition((3852570.0, -5075574.0, 276350.0),
                                                object_id="vehicle"),
                     geometry=PrimitiveGeometry("cylinder", scale=(5.0, 5.0, 20.0)))
vehicle.connect(0.0, "/status/vehicle/altitude")   # subscription, recorded at t=0
rec.add_object(vehicle)

rec.generate("my-launch.bag")   # rules policed -> .bag written atomically
```

The notebook [`cases/launch/small_launch_example.ipynb`](../cases/launch/small_launch_example.ipynb)
walks through a full example step by step, including read-back.

## More examples

The snippets below extend the recording `rec` from the complete example
(they assume `rec`, `vehicle` and the imports above exist; run them in
order). Field-by-field message definitions are in the
[Message reference](06-message-reference.md).

### A child object positioned relative to its parent

The object tree (`parent`) and the position/TF tree (`reference_id`) are
independent — here the antenna belongs to the vehicle in the object tree
**and** is positioned relative to it:

```python
from missionviz import RelativePosition

antenna = MissionObject("antenna", "Antenna", parent="vehicle")
antenna.add_snapshot(0.0,
                     position=RelativePosition("vehicle", "antenna", (0.0, 0.0, 6.0)),
                     geometry=PrimitiveGeometry("sphere", scale=(0.6, 0.6, 0.6)))
rec.add_object(antenna)
```

### An abstract object (no position)

Abstract objects never appear on the map — useful for networks, concepts,
ground segments:

```python
net = MissionObject("telecom_net", "Telecom network")   # no position in any snapshot
net.add_snapshot(0.0)
rec.add_object(net)
```

### Deactivating an object

A snapshot with `state=State.DEACTIVATED` kills the object from that time on
(born = first snapshot, died = last deactivation; reactivation clears died):

```python
from missionviz import State

booster = MissionObject("booster", "Booster", parent="vehicle")
booster.add_snapshot(0.0, position=EphemerisPosition((6.5e6, 0.0, 0.0), object_id="booster"),
                     geometry=PrimitiveGeometry("cylinder", scale=(2.0, 2.0, 20.0)))
booster.add_snapshot(150.0, state=State.DEACTIVATED)
rec.add_object(booster)
```

### Time-varying topic subscriptions

Every change is recorded as a new **full list** at its timestamp — declare
the topic first, then connect/disconnect:

```python
rec.add_topic(DataTopic("/thermal/battery_temp", "scalar",
                        {"t": [0.0, 600.0], "v": [20.0, 35.0]},
                        name="battery_temp", units="degC"))
vehicle.connect(100.0, "/thermal/battery_temp")        # subscribed from 100 s
vehicle.disconnect(200.0, "/status/vehicle/altitude")   # unsubscribed from 200 s
```

### Constant and step-interpolated topics

`const=True` marks a single-sample topic (zebra row in the UI); `interp="step"`
marks sparse series sampled only on change:

```python
rec.add_topic(DataTopic("/status/mode", "text",
                        {"t": [0.0], "v": ["NOMINAL"]},
                        name="mode", const=True, interp="step"))
rec.add_topic(DataTopic("/aero/Cd", "matrix",
                        {"t": [0.0],
                         "v": [[[0.5, 0.0, 0.0], [0.0, 0.5, 0.0], [0.0, 0.0, 0.5]]],
                         "row_labels": ["x", "y", "z"], "column_labels": ["x", "y", "z"]},
                        name="Cd", units="1", frame="body", const=True, interp="step"))
```

### Dark periods

`dark=[(t1, t2), …]` declares periods during which the topic sends **no
message** — real gaps between two consecutive samples, so `interp`/step
sampling does not read wrong data across the gap. Boundaries must be actual
sample times of the topic, no sample may fall strictly inside an interval,
and intervals must be well defined (`t1 < t2`, inside the recording),
time-ordered and non-overlapping — checked by `DarkRule` at `generate()`
time (structure — pairs of finite numbers — is checked when the `DataTopic`
is constructed):

```python
rec.add_topic(DataTopic("/telecom/link_quality", "scalar",
                        {"t": [0.0, 100.0, 200.0, 600.0],
                         "v": [-80.0, -75.0, -70.0, -65.0]},
                        name="link_quality", units="dB",
                        dark=[(100.0, 200.0)]))   # silent between the t=100 and t=200 messages
# connect it to an object like any other topic: vehicle.connect(0.0, "/telecom/link_quality")
```

### An event with a relative location

Events can carry either position message — here the staging event is located
10 m ahead in the vehicle's body frame. `shape`/`color` style the marker and
must be consistent within the kind group (`EventStyleRule`):

```python
rec.add_event(Event(150.0, "staging", "configuration",
                    position=RelativePosition("vehicle", "booster", (10.0, 0.0, 0.0)),
                    shape="diamond", color="#af52de"))
```

### An event at an absolute time

Instead of counting seconds from the recording start, give the event's
**absolute time** — `add_event_at` computes `t` against the recording epoch
and creates the same message `add_event(Event(t, ...))` would:

```python
rec.add_event_at("2026-03-01T14:05:00Z", "max-q", "derived")   # t = 300 s
```

`add_event_at` accepts ISO-8601 strings (UTC offsets like `+02:00` work) or
`datetime` objects (naive ones are read as UTC). The underlying helper is
exported too, for any `t` you need to compute yourself:

```python
from missionviz import t_from_absolute

t = t_from_absolute("2026-03-01T14:05:00Z", rec.epoch)   # -> 300.0
```

### A mesh geometry

`MeshGeometry` stores a mesh file address — glTF/GLB render directly in the
app; STL/DAE addresses are stored but need external conversion:

```python
from missionviz import MeshGeometry

payload = MissionObject("payload", "Payload", parent="vehicle")
payload.add_snapshot(0.0,
                     position=EphemerisPosition((6.5e6, 0.0, 10.0), object_id="payload"),
                     geometry=MeshGeometry("package://meshes/payload.glb", scale=(1.0, 1.0, 1.0)))
rec.add_object(payload)
```

## What `generate()` does

1. **The orchestrator polices the rules** — reserved `/mviz/` namespace, only
   the two missionviz position messages, object tree vs TF tree, connections
   referencing declared topics (and only actual changes recorded), sub-TF
   name/uniqueness rules (`TFRule`), geometry
   rules, active/deactivated state, time bounds and ordering. Any violation
   raises `RuleViolationError` with **one report listing all violations —
   nothing is written**. User errors are never corrected silently.
2. **The translator writes the `.bag`** — the latched `/mviz/meta` catalog,
   events, Object messages (**only on state change**), per-object `TopicList`
   connections, the **generated TF topics** under `/mviz/tf/` — main TFs
   at `/mviz/tf/<id>` (one per position segment) and sub-TF frames at
   `/mviz/tf/<name>` (from `add_tf`) — declared in the catalog, with the
   main TFs' `TFRef` link records, then the data topics. The file is published
   **atomically** (temp file + rename), so a running app never reads a
   half-written bag; it picks the new recording up with the **⟳** button or
   auto-refresh.

Generation is **deterministic**: unchanged inputs produce a byte-identical file.

## Reading a recording back (import)

```python
from missionviz import Recording, read_bag

rec = Recording.from_bag("my-launch.bag")  # model objects (classes above)
d   = read_bag("my-launch.bag")            # or the raw recording dict

# treat the information: inspect, modify, ...
print([o.id for o in rec.objects])
rec.object("vehicle").disconnect(10.0, "/status/vehicle/altitude")  # e.g. unsubscribe
rec.generate("my-launch-v2.bag")            # re-generate
```

- **Two levels**: `read_bag()` returns the recording **dict** (exactly the
  shape the translator's `write_bag()` consumes — every field preserved);
  `Recording.from_bag()` builds the **model classes** through the public
  `add_*` API, ready to inspect and modify.
- **Round-trip guarantee**: read → write reproduces the file **byte-for-byte**
  (verified on the committed demo recording — all 489,912 messages). The same
  holds through the model level: `Recording.from_bag(path).generate(out)`
  reproduces `path` exactly, provided the orchestrator rules accept the
  imported recording.
- **Format guards**: a file that is not a MissionViz recording (no
  `/mviz/meta`, a `/mviz/meta` definition that does not match this schema, or
  no `/mviz/objects`) is refused with a clear `ValueError` — never misread.
- **Error policy on import**: user errors found inside an otherwise valid bag
  are reported as plain-text lines in the returned dict's **`parse_errors`**
  list and the offending information is **ignored, never corrected** — the
  same policy as the app's Console tab. Clean bags carry no `parse_errors`
  key. Note that re-generating an imported recording runs the orchestrator
  rules again, so anything the rules forbid fails loudly at `generate()`.

What read-back normalizes (bag content is unaffected):

| On read | Comes back as |
|---|---|
| times | recovered from the bag timestamps at **1 ns resolution** (event times come from the `Event.t` float64 field and round-trip exactly) |
| catalog `units` | the stored string (comma-joined if several) |
| series metadata columns (`frame`, `frame_id`, ...) | a single scalar when every sample agrees, else one value per sample |
| object order | the bag's connection-record order (each object's `/mviz/objects/<id>/tf` connection is created in write order) — the order the recording was written in |
| object label/parent | object-level values from the first snapshot; a sample carries its own only when it differs |
| object position | rebuilt into the canonical `position_samples` series by joining the object's `tf_refs` links to the generated `/mviz/tf/<id>` topics — the Python API stays snapshot-based |
| sub-TFs | rebuilt as `add_tf` specs from the generated `/mviz/tf/<name>` topics the object's topics list connects to (first connecting object owns a shared sub-TF) |

### BagReader — the serving reader

The same `reader.py` module also provides **`BagReader`**, the shared *lazy*
reader the MissionViz app's backend loads a bag into and serves the frontend
from: catalog, objects and connections eagerly, topic series windows
(`read_window`) and raw message text (`read_topic_text` /
`read_topic_message`) on demand. Use `read_bag()` / `Recording.from_bag()`
for import-and-edit workflows; use `BagReader` when building a server over a
recording.

## Where to go next

- [Anatomy of a recording](01-anatomy-of-a-recording.md) — what ends up inside the file
- [Objects](02-objects.md) — snapshots, trees, states, geometry, connections
- [Data topics](03-data-topics.md) — kinds, series columns, constants, `interp`, dark periods
- [Message reference](06-message-reference.md) — every message parameter with type, units and definition, plus examples
