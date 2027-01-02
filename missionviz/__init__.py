"""missionviz — the user-facing module for creating MissionViz recordings.

Define the data with the model classes, then call `Recording.generate()`:

    from missionviz import (Recording, MissionObject, DataTopic, Event, Segment,
                            EphemerisPosition, RelativePosition, PrimitiveGeometry)

    rec = Recording("my-launch", "2026-03-01T14:00:00Z", 600.0)
    rec.add_segment(Segment("Ascent", 0.0, 152.0))
    rec.add_event(Event(0.0, "liftoff", "milestone"))
    rec.add_topic(DataTopic("/status/vehicle/altitude", "scalar",
                            {"t": t, "v": alt}, name="altitude", units="m"))
    vehicle = MissionObject("vehicle", "Launch vehicle")
    vehicle.add_snapshot(0.0, position=EphemerisPosition(pos, object_id="vehicle"),
                         geometry=PrimitiveGeometry("cylinder", scale=(5, 5, 20)))
    vehicle.connect(0.0, "/status/vehicle/altitude")
    rec.add_object(vehicle)
    rec.generate("my-launch.bag")   # orchestrator polices rules -> translator writes
    rec2 = Recording.from_bag("my-launch.bag")  # read it back (reader.py), treat, re-generate

Layout:
- `model.py`       — data classes (Position/Geometry/Recordable hierarchies)
- `rules.py`       — the Rule hierarchy policing the schema 3.0-bag rules
- `orchestrator.py`— Orchestrator base + MissionVizOrchestrator (fail fast)
- `translator/`    — the rosbag-writing code (Translator base, Ros1BagTranslator,
                     the Rosbag builder and write_bag dict writer)
- `reader.py`      — the reverse direction: read_bag() parses a .bag back into
                     a recording dict; Recording.from_bag() builds model objects;
                     BagReader is the shared lazy serving reader (the instance
                     the MissionViz backend serves the frontend from)

The message definitions these build on live in the missionviz_msgs package.
"""

from missionviz_msgs.bagio import (STATE_ACTIVE, STATE_DEACTIVATED,
                                   POSITION_NONE, POSITION_EPHEMERIS, POSITION_RELATIVE,
                                   ROS_TYPE_FOR_KIND, KIND_FOR_ROS_TYPE,
                                   META_TOPIC, EVENTS_TOPIC, OBJECTS_TOPIC,
                                   connections_topic, tf_topic)

from .model import (Recording, MissionObject, Snapshot, DataTopic, Event, Segment,
                    Recordable, State, PositionKind,
                    Position, NoPosition, EphemerisPosition, RelativePosition,
                    Geometry, PrimitiveGeometry, MeshGeometry,
                    position_from_dict, geometry_from_dict, t_from_absolute)
from .rules import (Rule, Violation, ReservedNamespaceRule, PositionRule,
                    ObjectTreeRule, ConnectionRule, TFRule, GeometryRule, StateRule,
                    LifecycleRule, EventStyleRule, DarkRule)
from .orchestrator import Orchestrator, MissionVizOrchestrator, RuleViolationError
from .translator import Translator, Ros1BagTranslator, Rosbag, write_bag
from .reader import read_bag, BagReader

__all__ = [
    # data model
    "Recording", "MissionObject", "Snapshot", "DataTopic", "Event", "Segment",
    "Recordable", "State", "PositionKind",
    "Position", "NoPosition", "EphemerisPosition", "RelativePosition",
    "Geometry", "PrimitiveGeometry", "MeshGeometry",
    "position_from_dict", "geometry_from_dict", "t_from_absolute",
    # rules + orchestrator
    "Rule", "Violation", "ReservedNamespaceRule", "PositionRule", "ObjectTreeRule",
    "ConnectionRule", "TFRule", "GeometryRule", "StateRule", "LifecycleRule", "EventStyleRule", "DarkRule",
    "Orchestrator", "MissionVizOrchestrator", "RuleViolationError",
    # translator (write) + reader (read back)
    "Translator", "Ros1BagTranslator", "Rosbag", "write_bag", "read_bag", "BagReader",
    # schema constants (convenience re-exports from missionviz_msgs)
    "STATE_ACTIVE", "STATE_DEACTIVATED",
    "POSITION_NONE", "POSITION_EPHEMERIS", "POSITION_RELATIVE",
    "ROS_TYPE_FOR_KIND", "KIND_FOR_ROS_TYPE",
    "META_TOPIC", "EVENTS_TOPIC", "OBJECTS_TOPIC",
    "connections_topic", "tf_topic",
]
