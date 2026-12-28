# 7 · Generating a recording with the `missionviz` module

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
    bag[("`.bag` file<br/>one recording")]
    tr -->|"writes"| bag
    bag -->|"reads"| rb
    treat -->|"generate() again"| tr
```

## Define the data (the model classes)

| Class | What it is |
|---|---|
| `Recording(name, epoch, duration_s)` | the whole recording; `add_event` / `add_segment` / `add_topic` / `add_object`, then `generate(path)` |
| `MissionObject(id, label, parent)` | an object: `add_snapshot(t, position, geometry, state, ...)` builds its time series; `set_topics` / `connect` / `disconnect` record its **time-varying topic subscriptions** |
| `DataTopic(path, kind, series, ...)` | a free-form data topic under its own structure; `kind` selects the message type (see [Data topics](03-data-topics.md)) |
| `Event(t, name, kind, payload, position)` / `Segment(name, t_start, t_end)` | timeline markers (see [Events and segments](04-events-and-segments.md)) |
| `EphemerisPosition(...)` / `RelativePosition(...)` | the only two possible positions — absolute or relative (see [Objects](02-objects.md)). Each snapshot takes the position it has **at that time**: switching between them mid-recording (and changing a relative position's `reference_id`) is legal — the reader splits the object's position into per-segment virtual topics (see [Changing position kind and reference frame mid-recording](02-objects.md#changing-position-kind-and-reference-frame-mid-recording)) |
| `PrimitiveGeometry(...)` / `MeshGeometry(...)` | RViz-style marker geometry: cube/sphere/cylinder/... primitives or a mesh file address |
| `State.ACTIVE` / `State.DEACTIVATED` | object alive/dead state on a snapshot |

## A complete example

```python
from missionviz import (Recording, MissionObject, DataTopic, Event, Segment,
                        EphemerisPosition, PrimitiveGeometry)

rec = Recording("my-launch", "2026-03-01T14:00:00Z", 600.0)
rec.add_segment(Segment("Ascent", 0.0, 152.0))
rec.add_event(Event(0.0, "liftoff", "milestone", {"site": "2.5 N 52.8 W"}))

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

## What `generate()` does

1. **The orchestrator polices the rules** — reserved `/mviz/` namespace, only
   the two missionviz position messages, object tree vs TF tree, connections
   referencing declared topics (and only actual changes recorded), geometry
   rules, active/deactivated state, time bounds and ordering. Any violation
   raises `RuleViolationError` with **one report listing all violations —
   nothing is written**. User errors are never corrected silently.
2. **The translator writes the `.bag`** — the latched `/mviz/meta` catalog,
   events, object snapshots and per-object `TopicList` connections, then the
   data topics. The file is published **atomically** (temp file + rename), so
   a running app never reads a half-written bag; it picks the new recording up
   with the **⟳** button or auto-refresh.

Generation is **deterministic**: unchanged inputs produce a byte-identical file.

## Reading a recording back (import)

```python
from missionviz import Recording, read_bag

rec = Recording.from_bag("my-launch.bag")  # model objects (classes above)
d   = read_bag("my-launch.bag")            # or the raw recording dict

# treat the information: inspect, modify, ...
print([o.id for o in rec.objects])
rec.object("vehicle").connect(10.0, "/status/vehicle/altitude")
rec.generate("my-launch-v2.bag")            # re-generate
```

- **Two levels**: `read_bag()` returns the recording **dict** (exactly the
  shape the translator's `write_bag()` consumes — every field preserved);
  `Recording.from_bag()` builds the **model classes** through the public
  `add_*` API, ready to inspect and modify.
- **Round-trip guarantee**: read → write reproduces the file **byte-for-byte**
  (verified on the committed demo recording — all 489,887 messages). The same
  holds through the model level: `Recording.from_bag(path).generate(out)`
  reproduces `path` exactly, provided the orchestrator rules accept the
  imported recording.
- **Format guards**: a file that is not a MissionViz recording (no
  `/mviz/meta`, a `/mviz/meta` definition that does not match this schema, or
  no `/mviz/objects`) is refused with a clear `ValueError` — never misread.
- **Error policy on import**: user errors found inside an otherwise valid bag
  are reported as plain-text lines in the returned dict's **`parse_errors`**
  list and the offending information is **ignored, never corrected** — the
  same policy as the app's Console tab (see
  [Current status](06-current-status.md)). Clean bags carry no `parse_errors`
  key. Note that re-generating an imported recording runs the orchestrator
  rules again, so anything the rules forbid fails loudly at `generate()`.

What read-back normalizes (bag content is unaffected):

| On read | Comes back as |
|---|---|
| times | recovered from the bag timestamps at **1 ns resolution** (event times come from the `Event.t` float64 field and round-trip exactly) |
| catalog `units` | the stored string (comma-joined if several) |
| series metadata columns (`frame`, `frame_id`, ...) | a single scalar when every sample agrees, else one value per sample |
| object order | the bag's connection-record order — the order the recording was written in |
| object label/parent | object-level values from the first snapshot; a sample carries its own only when it differs |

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
- [Data topics](03-data-topics.md) — kinds, series columns, constants, `interp`
- [Current status and lifecycle](06-current-status.md) — guards, error policy, where recordings live
