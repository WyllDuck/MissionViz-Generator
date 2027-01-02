# The MissionViz recording format — documentation

This folder documents the **file format** of a MissionViz recording — what is
inside a `.bag` file and how it is organized. It is written for someone who
wants to *understand the format*, not the code.

**Current status: schema `3.0-bag`** (object-based). One `.bag` file = one
recording. Format guards refuse files that are not MissionViz recordings
with a clear error (the `/mviz/meta` definition must match and
`/mviz/objects` must exist).

## The big picture

```mermaid
flowchart LR
    producer["Producer<br/>(notebook, demo generator,<br/>or the missionviz module)"]
    bag[(".bag file<br/>one recording")]
    app["MissionViz app"]
    views["3D globe · 2D/3D plots<br/>timeline · inspectors"]

    producer -->|"writes atomically<br/>(temp file + rename)"| bag
    bag -->|"reads topics & messages"| app
    app --> views
```

Everything the app shows — globe tracks, plots, the timeline, the object
tree — comes out of the topics stored in that one file.

## Documents

| # | Document | What it explains |
|---|---|---|
| 1 | [Anatomy of a recording](01-anatomy-of-a-recording.md) | The topic layout inside the file: the reserved `/mviz/` namespace vs your own data topics, and what each reserved topic carries |
| 2 | [Objects](02-objects.md) | The object model: snapshots, the object tree vs the TF tree, alive/dead/idle states, abstract vs real objects, **TFs** (main TF per real object + sub-TF frames with no object), **generated TF topics** (stored, declared, linked by address), geometry, and topic connections |
| 3 | [Data topics](03-data-topics.md) | Free-form topic paths, the kind → ROS message type table, series columns, catalog metadata, **constants vs regular topics**, the `interp` flag (values in use and consumers), and **dark periods** (silent gaps between messages) |
| 4 | [Events and segments](04-events-and-segments.md) | Timeline markers: events (with kinds, optional locations) and segments (named mission phases) |
| 5 | [Time, frames and encoding](05-time-frames-encoding.md) | Epoch and `t`, absolute message stamps, reference frames, quaternion order, and the binary wire encoding the app uses to read series |
| 6 | [Message reference](06-message-reference.md) | The `missionviz_msgs` messages field by field — every parameter with type, units and definition, plus an example per message (incl. the `TFRef` link message), and the standard ROS messages used for data topics |
| 7 | [Message extensions (planned)](07-message-extensions.md) | Messages planned for incorporation — video, sound, lines, dots, polygons, vectors, 2D/3D shapes, int/float/string — each with the standard ROS/RViz message that would carry it, parameter tables and examples; plus a list of other candidates |
| 8 | [Generating with the module](08-generating-with-the-module.md) | The `missionviz` Python module: define data with classes → `generate()` (rules → translator), and read a `.bag` back with `read_bag()` / `Recording.from_bag()` to inspect, modify and re-generate |

## Status at a glance

| Aspect | Status |
|---|---|
| Current format | **schema 3.0-bag** — object-based, flat topic catalog |
| Format guards | non-MissionViz files **refused** at load (clear error) |
| Reserved namespace | `/mviz/` — meta, events, objects, per-object topic connections |
| Data topics | free-form paths under their own structure, never under `/mviz/` |
| Object positions | only `EphemerisSample` (absolute) or `RelativeState` (relative) |
| Object geometry | RViz-style `visualization_msgs/Marker` (mesh file address or primitives) |
| Topic membership | per-object `TopicList` connections — a topic can belong to several objects |
| Error policy | user errors are **reported, never corrected**; the offending information is ignored |
