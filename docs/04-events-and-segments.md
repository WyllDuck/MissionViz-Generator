# 4 · Events and segments

Events and segments are the timeline's markers. Both are simple metadata —
events live on their own reserved topic, segments ride inside the latched
catalog.

## Events — `/mviz/events`

One `missionviz_msgs/Event` message per event:

| Field | Meaning |
|---|---|
| `header.stamp` | event time (absolute: epoch + t) |
| `t` | seconds since epoch (convenience copy of the stamp) |
| `name` | e.g. `liftoff`, `staging`, `SECO` |
| `kind` | free-form string — the timeline **sublevel** grouping (`imported`, `derived`, `milestone`, `configuration`, ...) |
| `payload_json` | optional JSON payload (see below) |
| `position_kind` + `ephemeris` / `relative` | **optional location**: `0` = none, `1` = absolute (`EphemerisSample`), `2` = relative to a frame (`RelativeState`) |

### Payloads carry structure

`payload_json` is free-form JSON, but some keys have meaning for the app:

| Key | Effect |
|---|---|
| `frame_edges_killed` | list of `body:<child>-><parent>` edges whose TF link is **killed** from this event on (e.g. staging at 152 s kills `booster→vehicle`). The recorded relative measurements stay valid — only the edge becomes inactive. |
| `objects_deactivated` / `parts_died` | informational: which objects die at this event (the object snapshots themselves carry the actual `state`). |

### Located events

An event can carry a position (same two position messages as objects), so the
app can draw its label on the globe at the right place. Events without a
location still appear on the timeline.

```mermaid
flowchart LR
    subgraph events["/mviz/events — one message per event"]
        e1["liftoff · t=0 · milestone"]
        e2["staging · t=152 · configuration<br/>payload: frame_edges_killed"]
        e3["SECO · t=520 · milestone<br/>payload: orbit"]
    end
    e2 -->|"kills TF edge"| edge["booster → vehicle<br/>(RelativeState edge)"]
    e1 -.->|"optional location"| loc["EphemerisSample or<br/>RelativeState"]
```

## Segments — inside `/mviz/meta`

`Segment` messages are carried in the latched `RecordingMeta.segments[]`:

| Field | Meaning |
|---|---|
| `name` | mission phase name, e.g. `Stage 1 ascent` |
| `t_start` / `t_end` | seconds since epoch |

Segments **may overlap** — the app packs them into timeline lanes:

```text
t = 0         152         520        600 s
│─────────────│───────────│──────────│
├─ Stage 1 ascent ─┤├─ Stage 2 burn ─┤├── Orbit ──┤
│      ├── booster return ──────────┤          ← overlaps stage 2 + orbit
│      ├── fairing fall ──────┤                  ← overlaps stage 2
└── booster lifetime 0…152 ┘
```

Clicking a segment in the app selects that time period across all views.
