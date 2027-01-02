"""Shared schema constants and topic-path helpers for MissionViz recordings.

DEFINITIONS SIDE of the missionviz_msgs package — used by READERS (the
MissionViz app imports these) and by the writer in the missionviz module
(missionviz/translator/bagio.py). The message definitions themselves live in
msg/ + types.py + matrix.py; the rosbag-writing code lives in the missionviz
module's translator/ subfolder.

Schema 3.0-bag (object-based):
- Topics live under their OWN structure (e.g. /telecom/link_quality); the path
  does not assign ownership. Objects connect to topics through the reserved
  per-object subtopic /mviz/objects/<id>/topics (missionviz_msgs/TopicList).
- Objects are a time series of full snapshots on /mviz/objects
  (missionviz_msgs/Object): id, label, parent (object tree, not the TF tree),
  state (active/deactivated), and an RViz-style visualization_msgs/Marker
  geometry (MESH_RESOURCE file address or CUBE/SPHERE/CYLINDER/... primitives).
  Snapshots are written only on change; position does NOT live in them.
- Position is stored in generated TF topics under /mviz/tf/<id>[/n]
  (EphemerisSample / RelativeState series, declared in /mviz/meta), written
  by the module at generate() time; the object links to its active main TF
  through the reserved subtopic /mviz/objects/<id>/tf
  (missionviz_msgs/TFRef records). Sub-TFs live at /mviz/tf/<name>.

`type` is the display kind (quaternion | scalar | text | matrix | ephemeris |
relative_state) and maps to a ROS message type via ROS_TYPE_FOR_KIND.
"""

from .types import epoch_to_ns  # re-exported (readers import it from here)
from .matrix import MATRIX_ROS_TYPE

ROS_TYPE_FOR_KIND = {
    "quaternion": "geometry_msgs/QuaternionStamped",
    "scalar": "std_msgs/Float64",
    "text": "std_msgs/String",
    "matrix": MATRIX_ROS_TYPE,
    "ephemeris": "missionviz_msgs/EphemerisSample",
    "relative_state": "missionviz_msgs/RelativeState",
}
KIND_FOR_ROS_TYPE = {v: k for k, v in ROS_TYPE_FOR_KIND.items()}

META_TOPIC = "/mviz/meta"        # latched missionviz_msgs/RecordingMeta
EVENTS_TOPIC = "/mviz/events"    # one missionviz_msgs/Event per event
OBJECTS_TOPIC = "/mviz/objects"  # time series of missionviz_msgs/Object snapshots

# visualization_msgs/Marker type constants (ROS1)
MARKER_TYPES = {
    "arrow": 0, "cube": 1, "sphere": 2, "cylinder": 3, "line_strip": 4,
    "line_list": 5, "cube_list": 6, "sphere_list": 7, "points": 8,
    "text": 9, "mesh": 10, "triangle_list": 11,
}
MARKER_TYPE_NAMES = {v: k for k, v in MARKER_TYPES.items()}

# State constants (Object.msg / Event.msg share the position constants)
STATE_ACTIVE = 0
STATE_DEACTIVATED = 1
STATE_IDLE = 2
# Event.msg position-location constants (events keep inline positions)
POSITION_NONE = 0
POSITION_EPHEMERIS = 1
POSITION_RELATIVE = 2

# Generated TF (frame) topics live under this reserved prefix (system-written).
# Main TFs: /mviz/tf/<object_id>[/n] (one per position segment of the object).
# Sub-TFs:  /mviz/tf/<name> (module-generated frames connected to objects via
# their topics list — they have no object of their own).
TF_PREFIX = "/mviz/tf"


def connections_topic(object_id: str) -> str:
    """Reserved per-object subtopic carrying its TopicList connections."""
    return f"{OBJECTS_TOPIC}/{object_id}/topics"


def tf_topic(object_id: str, segment: int = 1) -> str:
    """Stored generated main-TF topic path for an object's segment
    (1-based): /mviz/tf/<id>, /mviz/tf/<id>/2, ..."""
    base = f"{TF_PREFIX}/{object_id}"
    return base if segment <= 1 else f"{base}/{segment}"


def subtf_topic(name: str) -> str:
    """Stored generated sub-TF topic path: /mviz/tf/<name> (global frame
    namespace — a sub-TF has no object of its own)."""
    return f"{TF_PREFIX}/{name}"


def tf_link_topic(object_id: str) -> str:
    """Reserved per-object subtopic carrying its TFRef main-TF link records."""
    return f"{OBJECTS_TOPIC}/{object_id}/tf"


def normalize_path(path: str) -> str:
    """Ensure a topic path starts with exactly one '/'."""
    return "/" + str(path).lstrip("/")


