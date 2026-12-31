# Catalog entry for one topic (carried latched inside RecordingMeta, so
# `rostopic list`/`rostopic info`-style metadata rides with the bag itself).
# Topics live under their OWN structure (e.g. /telecom/link_quality,
# /propulsion/thrust) — the path does not assign ownership; objects connect
# to topics via /mviz/objects/<id>/topics (missionviz_msgs/TopicList).
string topic           # full topic path, e.g. /telecom/link_quality
string name            # display name, e.g. link_quality
string ros_type        # ROS1 message type, e.g. std_msgs/Float64
string units           # "" or unit; position uses "deg,deg,m"
string frame           # "" | LLA | body | ...
float64 t_start        # s since epoch
float64 t_end
bool const             # constant topic: single sample, zebra row in the UI
int32 max_points       # server-side decimation cap for this topic (0 = default)
string interp          # "" | "step" (sparse: sample only on change)
# Dark periods: flat pairs [t1, t2, t3, t4, ...] (s since epoch) during which
# the topic sends NO message. Each boundary must be an actual sample time of
# this topic and no sample may fall strictly between the pair — a dark
# interval marks a real gap between two consecutive messages, so readers must
# not interpolate/hold values across it (DarkRule enforces this). [] = never dark.
# Dark is TOPIC-level silence — distinct from an object's idle state
# (Object.msg), which keeps the object alive but draws nothing on the map.
float64[] dark
