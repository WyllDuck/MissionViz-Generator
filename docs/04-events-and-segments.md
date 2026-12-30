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
| `shape` | marker shape name: `circle` · `square` · `triangle` · `diamond` · `star` · `cross` · `pentagon` · `hexagon`; `""` = app default |
| `color` | CSS hex color (`#rrggbb` or `#rrggbbaa`); `""` = app default |
| `position_kind` + `ephemeris` / `relative` | **optional location**: `0` = none, `1` = absolute (`EphemerisSample`), `2` = relative to a frame (`RelativeState`) |

### Event styling is defined in the message

`shape` and `color` ride in each Event message, so a recording carries its own
timeline styling. The app styles events **per kind group** (the timeline
sublevels), so the generator enforces consistency with the **EventStyleRule**:
within one `kind` group, all specified (non-empty) `shape` values must be
identical and all specified `color` values must be identical. Empty values
mean "not specified" (the app default applies) and may be mixed with
specified ones. Shape names must be known to the app; colors must be CSS hex.
User overrides in the app (right-click an event marker) are saved per kind in
the browser and win over the bag values.

### Located events

An event can carry a position (same two position messages as objects), so the
app can draw its label on the globe at the right place. Events without a
location still appear on the timeline.

```mermaid
flowchart LR
    subgraph events["/mviz/events — one message per event"]
        e1["liftoff · t=0 · milestone"]
        e2["staging · t=152 · configuration"]
        e3["SECO · t=520 · milestone"]
    end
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
