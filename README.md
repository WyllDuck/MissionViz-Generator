# MissionViz Generator

ROS1 `.bag` **recording generation** for [MissionViz](https://github.com/WyllDuck/MissionViz):
the message definitions that fix the recording format, the module that writes
recordings, and the example recordings themselves.

> **New here?** The file format is documented in [`docs/`](docs/README.md) —
> start with [the anatomy of a recording](docs/01-anatomy-of-a-recording.md).
> A runnable example: [`cases/launch/small_launch_example.ipynb`](cases/launch/small_launch_example.ipynb).

## Repository structure

```text
MissionViz-Generator/
├── missionviz/                  # the generation module (writes recordings)
│   ├── model.py                 #   data classes (Recording, MissionObject, ...)
│   ├── rules.py                 #   rule checks policed before writing
│   ├── orchestrator.py          #   validates rules, then calls the translator
│   ├── reader.py                #   the reverse direction: read a .bag back
│   │                            #     (read_bag, Recording.from_bag) + BagReader,
│   │                            #     the lazy serving reader the app backend uses
│   └── translator/              #   the rosbag-writing code (ALL of it)
│       ├── rosbag.py            #     append-style .bag builder + writer-side
│       │                        #       helpers (build_msg, matrix_fields, cdr/ros1)
│       └── bagio.py             #     recording-dict -> .bag writer + field builders
├── missionviz_msgs/             # the message DEFINITIONS (the format itself)
│   ├── msg/*.msg                #   RecordingMeta, Object, Event, TopicInfo, ...
│   ├── types.py                 #   rosbags TypeStore registration
│   ├── matrix.py                #   matrix label convention + reader-side decode
│   └── bagio.py                 #   shared constants (topic paths, states, kinds)
├── cases/launch/                # example recordings
│   ├── make_bag.py              #   regenerate the full demo recording
│   ├── write_demo_bag.py        #   the demo scenario
│   ├── small_launch_example.ipynb # notebook: build a small bag step by step
│   ├── invented-ascent-multipart.bag  # full demo recording (the app's default)
│   └── small-launch-example.bag       # the notebook's recording
├── docs/                        # ← the file-format documentation (start here)
├── requirements.txt
└── README.md                    # ← you are here
```

## The big picture

```mermaid
flowchart LR
    subgraph repo["This repository"]
        direction TB
        defs["missionviz_msgs<br/>message definitions<br/>(the format)"]
        gen["missionviz<br/>model → rules → orchestrator<br/>→ translator (write)<br/>reader (read back)"]
        cases["cases/launch<br/>example recordings"]
    end
    bag[(".bag recording file")]
    app["MissionViz app<br/>(separate repository)"]

    defs -->|"defines the messages"| gen
    defs -->|"defines the messages"| app
    gen -->|"writes: generate()"| bag
    bag -->|"reads back: read_bag() /<br/>Recording.from_bag()"| gen
    cases -->|"ships"| bag
    bag -->|"reads"| app
```

One `.bag` file = one recording. Inside the file, topics are organized like a
small file system — a reserved `/mviz/` namespace for the recording's own
bookkeeping, plus your data topics under their own structure:

```text
recording.bag
├── /mviz/meta                  latched catalog (name, epoch, segments, topics)
├── /mviz/events                one message per event
├── /mviz/objects               time series of object snapshots
├── /mviz/objects/<id>/topics   time-varying subscriptions: one full topic list per change
└── /your/own/topic/paths       data topics (telemetry, ephemeris, ...)
```

## Recordings shipped here

| File | Contents |
|---|---|
| `cases/launch/invented-ascent-multipart.bag` | full demo: 13 objects, 62 topics, 13 events, 7 segments, 6000 s — the app's default recording |
| `cases/launch/small-launch-example.bag` | the notebook's small example: 4 objects, 7 topics, 5 events, 600 s |

Regenerate either with `python cases/launch/make_bag.py` (full demo) or by
running the notebook — details in [docs/06-current-status.md](docs/06-current-status.md).
