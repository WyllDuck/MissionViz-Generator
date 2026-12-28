"""Translator subfolder — the missionviz module's rosbag-writing code.

- `base.py`    — Translator abstract base class
- `ros1.py`    — Ros1BagTranslator: recording dict -> ROS1 .bag file
- `rosbag.py`  — append-style Rosbag builder + writer-side helpers
                 (build_msg, matrix_fields, cdr/ros1 type-name conversion)
- `bagio.py`   — write_bag dict writer + recording-level field builders

The message definitions these serialize live in missionviz_msgs.
"""

from .base import Translator
from .ros1 import Ros1BagTranslator
from .rosbag import Rosbag, build_msg, matrix_fields, cdr, ros1
from .bagio import write_bag, meta_fields, event_fields, marker_fields, object_fields

__all__ = [
    "Translator", "Ros1BagTranslator",
    "Rosbag", "build_msg", "matrix_fields", "cdr", "ros1",
    "write_bag", "meta_fields", "event_fields", "marker_fields", "object_fields",
]
