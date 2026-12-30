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
    end
    subgraph free["Free-form namespace — your own structure"]
        eph["/ephemeris/vehicle"]
        att["/attitude/vehicle"]
        status["/status/vehicle/alt"]
        prop["/propulsion/vehicle/thrust"]
        telecom["/telecom/link_quality"]
        elec["/electrical/battery_voltage"]
    end
    meta ~~~ events ~~~ objects ~~~ conn
    eph ~~~ att ~~~ status ~~~ prop ~~~ telecom ~~~ elec
```

**The rule:** data topics live under their **own** structure and never under
`/mviz/`. The topic path does **not** assign ownership — objects connect to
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
│   └── objects/<id>/topics                   TopicList: connected topic paths
│       ├── vehicle/topics
│       ├── booster/topics
│       └── ...                               one per object, per update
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
| `/mviz/objects` | `missionviz_msgs/Object` | **Time series of full snapshots** — one message per object per update. This is what defines the objects. See [Objects](02-objects.md). |
| `/mviz/objects/<id>/topics` | `missionviz_msgs/TopicList` | Time series of **full** topic-path lists: which data topics the object is connected to **at that time**. **Every subscription change must be recorded** as a new message at its timestamp — see [Objects](02-objects.md#subscription-changes-over-time--the-rules). |
| `/mviz/objects/<id>/position` | *(virtual — not stored)* | The reader **serves** each positioned object's snapshot position as a virtual topic with the same column layout as a real ephemeris/relative topic, so plots and the globe consume object position like any topic. |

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
