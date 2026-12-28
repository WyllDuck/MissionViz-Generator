"""Standard ROS Float64MultiArray helpers for MissionViz matrix topics.

DEFINITIONS SIDE of the missionviz_msgs package (shared by readers and writers).

The numeric representation is ordinary ROS1 ``std_msgs/Float64MultiArray``:
two layout dimensions and row-major float64 data. ROS dimension labels name a
dimension, not each row/column, so MissionViz uses an optional, namespaced JSON
label convention to retain per-row/per-column names without changing the
message type or numeric payload::

    dim[0].label = "mviz-row-labels:[\"x\",\"y\",\"z\"]"
    dim[1].label = "mviz-column-labels:[\"x\",\"y\",\"z\"]"

Other ROS consumers can ignore those strings and read the matrix normally.

This module keeps the convention constants and the reader-side decode
(`matrix_from_message`); the writer-side encoder (`matrix_fields`) lives with
the rosbag-writing code in `missionviz/translator/rosbag.py`.
"""

import json

MATRIX_ROS_TYPE = "std_msgs/Float64MultiArray"
ROW_LABEL_PREFIX = "mviz-row-labels:"
COLUMN_LABEL_PREFIX = "mviz-column-labels:"


def _dimension_labels(dim, prefix: str, count: int) -> list[str]:
    label = getattr(dim, "label", "") or ""
    if not label.startswith(prefix):
        return []
    try:
        values = json.loads(label[len(prefix):])
    except (TypeError, json.JSONDecodeError):
        return []
    if not isinstance(values, list) or len(values) != count:
        return []
    return [str(v) for v in values]


def matrix_from_message(message) -> tuple[list[list[float]], list[str], list[str]]:
    """Decode one message into nested values plus optional row/column labels."""
    dims = list(message.layout.dim)
    if len(dims) != 2:
        raise ValueError(f"MissionViz matrix topics need exactly 2 layout dimensions, got {len(dims)}")
    rows, cols = int(dims[0].size), int(dims[1].size)
    data = list(message.data)
    offset = int(getattr(message.layout, "data_offset", 0) or 0)
    if rows < 1 or cols < 1 or offset < 0 or len(data) < offset + rows * cols:
        raise ValueError(f"matrix layout {rows}x{cols} at offset {offset} does not match {len(data)} data values")
    data = data[offset:offset + rows * cols]
    values = [[float(data[r * cols + c]) for c in range(cols)] for r in range(rows)]
    return (
        values,
        _dimension_labels(dims[0], ROW_LABEL_PREFIX, rows),
        _dimension_labels(dims[1], COLUMN_LABEL_PREFIX, cols),
    )
