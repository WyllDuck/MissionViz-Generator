# 6 · Current status and lifecycle

## Format version status

| Schema | Status |
|---|---|
| **`3.0-bag`** (object-based) | **current** — objects as snapshot time series on `/mviz/objects`, flat topic catalog, free-form data topics, per-object `TopicList` subscription time series (every change recorded) |

Format guards are enforced by the format itself: the reader checks that the
`/mviz/meta` connection's message definition (md5) matches the current
`RecordingMeta` and that `/mviz/objects` exists — otherwise it raises a clear
error (an upload gets HTTP 400 with the message). Non-MissionViz files are
never silently misread.

## How the reader treats the format

```mermaid
flowchart TB
    bag[("`.bag` file")] --> read["Reader"]
    read --> catalog["catalog: topics, objects,<br/>events, segments"]
    read --> virt["virtual topics<br/>/mviz/objects/&lt;id&gt;/position"]
    read --> errors{"user errors<br/>found in the bag?"}
    errors -->|"yes"| report["plain-text report in the app's<br/>Console tab + parse_errors[]<br/>— never corrected, offending<br/>information is ignored"]
    errors -->|"no"| ok["clean catalog"]
    catalog --> app["globe · plots · timeline"]
    virt --> app
```

- **Virtual position topics**: each positioned object's snapshot position is
  served as `/mviz/objects/<id>/position` (same columns as a real
  ephemeris/relative topic) so views consume object position like any topic —
  derived on read, never stored; see [Objects](02-objects.md) for the full
  mechanism and how it differs from a real `/ephemeris/...` data topic.
- **Shared reader**: the app backend reads bags through
  `missionviz.reader.BagReader` (this repository) — the lazy serving reader
  instance; `read_bag()` / `Recording.from_bag()` are the import API (see
  [Generating with the module](07-generating-with-the-module.md)).
- **Error policy**: user errors found in the bag are **reported as plain-text
  lines, never corrected** — the offending information is ignored. Reported
  kinds include: unknown parents, parent cycles, connections to undeclared
  topics, invalid state/position_kind, unsupported geometry, reserved-namespace
  or undeclared topics. They surface in the app's permanent **Console** tab
  and in `catalog.parse_errors[]`.
- **Relative objects** (position via `RelativeState`) are drawn through the
  functional TF graph: parent pose ∘ relative transform.
- **Time-varying subscriptions**: `/mviz/objects/<id>/topics` carries one
  full-list `TopicList` per subscription change; the reader exposes the whole
  history in the catalog (`objects[].connections.t` / `.topics`) and the app
  timeline follows the active list at the playhead. See
  [Objects](02-objects.md#subscription-changes-over-time--the-rules).

## How a recording is produced

```mermaid
flowchart LR
    data["1 · Define the data<br/>(classes: Recording, MissionObject,<br/>DataTopic, Event, Position, Geometry)"]
    rules["2 · Orchestrator polices the rules<br/>(reserved namespace, positions,<br/>trees, connections, geometry, state, time)"]
    fail["✗ RuleViolationError<br/>one report, all violations<br/>nothing written"]
    tr["3 · Translator writes the .bag<br/>(Rosbag builder / write_bag)<br/>atomic: temp file + rename"]
    bag[("`.bag` file")]
    app["4 · App picks it up<br/>⟳ reload / watch auto-refresh"]
    back["↺ Import: read_bag() /<br/>Recording.from_bag()<br/>read → treat → re-generate"]

    data --> rules
    rules -->|"violations"| fail
    rules -->|"clean"| tr
    tr --> bag
    bag --> app
    bag -->|"read back"| back
    back -->|"generate() again<br/>(byte-identical round-trip)"| tr
```

- The **`missionviz` module** (this repo) is the user-facing way to do step 1–3
  with classes, and to read a recording back (import → treat → re-generate);
  see [Generating with the module](07-generating-with-the-module.md).
  `cases/launch/small_launch_example.ipynb` walks through it.
- The **demo generator** (`cases/launch/make_bag.py` + `write_demo_bag.py`)
  produces the full demo recording the same way, from a fixed scenario.
- Writers always publish **atomically** (temp file + `os.replace`), so the
  app's file watcher never reads a half-written bag; a running app picks up an
  atomically replaced recording via the **⟳** button or auto-refresh — no
  restart needed.

## Where recordings live

| Recording | Location | Notes |
|---|---|---|
| Full demo | `cases/launch/invented-ascent-multipart.bag` | committed here; **the app's default recording** (the app opens `generator/cases/launch/` by default) |
| Notebook example | `cases/launch/small-launch-example.bag` | output of `small_launch_example.ipynb` |
| Your own | anywhere — point the app at it with the `MVIZ_BAG` environment variable, File ▸ Open upload, or the compose volume (`./generator/cases/launch`) | |

Regenerate the demo with `python cases/launch/make_bag.py` (writes
`cases/launch/invented-ascent-multipart.bag` by default; `MVIZ_BAG_OUT`
overrides the output path). Generation is deterministic: unchanged inputs
produce a byte-identical file.
