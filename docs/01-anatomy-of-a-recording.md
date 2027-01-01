# 1 · Anatomy of a recording

One `.bag` file = one recording. The file is a standard **ROS1 bag** (rosbag
v2.0 format, lz4-compressed chunks) that any ROS tool can open with
`rostopic echo` / `rostopic list` — no ROS installation is needed to read it
(the pure-Python `rosbags` library does it).

Inside the file, topics are organized like a small file system. There are two
kinds of topics:

```mermaid
flowchart TB
    subgraph reserved["Reserved namespace — /mviz/ (bookkeeping, written by the format)"]
        meta["/mviz/meta<br/>latched catalog"]
        events["/mviz/events<br/>one message per event"]
        objects["/mviz/objects<br/>object snapshot time series"]
        conn["/mviz/objects/&lt;id&gt;/topics<br/>topic connections per object"]
        pos["/mviz/position/&lt;id&gt;<br/>generated position topics (proposed)"]
        link["/mviz/objects/&lt;id&gt;/position<br/>position link records (proposed)"]
    end
    subgraph free["Free-form namespace — your own structure"]
        eph["/ephemeris/vehicle"]
        att["/attitude/vehicle"]
        status["/status/vehicle/alt"]
        prop["/propulsion/vehicle/thrust"]
        telecom["/telecom/link_quality"]
        elec["/electrical/battery_voltage"]
    end
    meta ~~~ events ~~~ objects ~~~ conn ~~~ pos ~~~ link
    eph ~~~ att ~~~ status ~~~ prop ~~~ telecom ~~~ elec
```

**The rule:** data topics live under their **own** structure and never under
`/mviz/` — with one proposed exception: the **system-generated position
topics** under `/mviz/position/<id>` (see
[Objects](02-objects.md#generated-position-topics-stored-declared-linked-by-address)).
The topic path does **not** assign ownership — objects connect to
topics explicitly (see [Objects](02-objects.md)), so the same topic can belong
to several objects.

## The topic tree inside a recording

```text
invented-ascent-multipart.bag                 ← one recording (6000 s)
│
├── /mviz/                                    ← RESERVED namespace
│   ├── meta                                  latched RecordingMeta (the catalog)
│   ├── events                                one Event message per event (13)
│   ├── objects                               time series of Object snapshots
│   ├── objects/<id>/topics                   TopicList: connected topic paths
│   │   ├── vehicle/topics
│   │   ├── booster/topics
│   │   └── ...                               one per object, per update
│   ├── objects/<id>/position                 position link records (proposed)
│   └── position/<id>[/n]                     generated position topics (proposed)
│
└── <free-form paths>                         ← DATA topics, own structure
    ├── ephemeris/vehicle                     absolute state (EphemerisSample)
    ├── attitude/vehicle                      orientation (QuaternionStamped)
    ├── tf/booster                            relative state (RelativeState)
    ├── status/vehicle/alt                    scalar telemetry (Float64)
    ├── status/electronics_bay/status         text messages (String)
    ├── propulsion/vehicle/thrust             scalar telemetry
    ├── telecom/link_quality                  scalar telemetry
    ├── electrical/battery_voltage            scalar telemetry
    └── aero/vehicle/Cd                       matrix (Float64MultiArray)
```

## What each reserved topic carries

| Topic | Message | Role |
|---|---|---|
| `/mviz/meta` | `missionviz_msgs/RecordingMeta` | **Latched** catalog: recording name, epoch, duration, segments, and the **flat topic list** (`TopicInfo[]`). This is the `rostopic list`/`info` equivalent — it rides inside the bag itself. Objects are *not* declared here. |
| `/mviz/events` | `missionviz_msgs/Event` | One message per event (liftoff, staging, SECO, ...). See [Events and segments](04-events-and-segments.md). |
| `/mviz/objects` | `missionviz_msgs/Object` | **Time series of full snapshots** — one message per object per update, written **only on change** (proposed redesign: position no longer inline). This is what defines the objects. See [Objects](02-objects.md). |
| `/mviz/objects/<id>/topics` | `missionviz_msgs/TopicList` | Time series of **full** topic-path lists: which data topics the object is connected to **at that time**. **Every subscription change must be recorded** as a new message at its timestamp — see [Objects](02-objects.md#subscription-changes-over-time--the-rules). |
| `/mviz/objects/<id>/position` | `missionviz_msgs/PositionRef` (proposed) | Time series of **position link records**: the address of the object's active generated position topic at that time (same full-record-at-change-time pattern as connections). |
| `/mviz/position/<id>[/n]` | `missionviz_msgs/EphemerisSample` / `RelativeState` (proposed) | **Generated position topics** — stored by the module at `generate()` time, one per position segment, declared in `/mviz/meta` with full `TopicInfo`. See [Objects](02-objects.md#generated-position-topics-stored-declared-linked-by-address). |

## Message stamps

Every message carries a `std_msgs/Header` whose `header.stamp` is the
**absolute** time: `epoch + t` in nanoseconds, where `t` is seconds since the
recording epoch (see [Time, frames and encoding](05-time-frames-encoding.md)).
The latched `/mviz/meta` message is stamped at `t = 0`.

## Reading it with standard ROS tools

```bash
rostopic list  -b recording.bag        # all topics (reserved + data)
rostopic echo  -b recording.bag /mviz/meta
rostopic echo  -b recording.bag /mviz/objects
```

The MissionViz app reads the same file through the pure-Python `rosbags`
library — the shared reader lives in `missionviz/reader.py` (see
[Generating with the module](08-generating-with-the-module.md) for the
read-back API).

## Terminology note: virtual topics are reserved for macro topics

The term **virtual topic** is reserved for a planned feature: topics
**computed on the fly** from other topics via **macros** — for example a
system that generates `visualization_msgs/Marker` messages using information
from data topics (a marker whose position or color follows a telemetry
topic). Such topics would **not be stored in the bag**; they are derived at
read/app time.

Object position topics are **not** virtual topics: under the proposed
redesign they are generated by the module at `generate()` time and **stored**
in the bag under `/mviz/position/<id>` (see
[Objects](02-objects.md#generated-position-topics-stored-declared-linked-by-address)).
