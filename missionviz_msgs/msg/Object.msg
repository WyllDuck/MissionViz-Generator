# One object in the recording (vehicle, boat, subsystem, abstract concept...).
# Published as a TIME SERIES of full snapshots on the reserved topic
# /mviz/objects (one message per object per update, echo-able with
# `rostopic echo /mviz/objects`). Snapshots are written ONLY ON CHANGE:
# a new snapshot is emitted when a non-position field changes (born, label,
# parent, state, geometry). Position does NOT live in this message — it is
# stored in the generated position topics under /mviz/position/<id>[/n]
# (EphemerisSample / RelativeState series), linked to the object through
# the reserved subtopic /mviz/objects/<id>/position (missionviz_msgs/PositionRef).
# A new snapshot updates the previous state of the same object id; a snapshot
# with state=STATE_DEACTIVATED kills the object (it stops transmitting
# topics under its name); state=STATE_IDLE keeps it alive but not drawn
# (an idle period starts at the IDLE snapshot and ends at the next
# ACTIVE/DEACTIVATED snapshot — position topics keep emitting meanwhile).
#
# Objects form their own tree via `parent` — this is NOT the position/TF
# tree. Data topics are connected to objects through the reserved per-object
# subtopic /mviz/objects/<id>/topics (missionviz_msgs/TopicList).
std_msgs/Header header # header.stamp = snapshot time (absolute)
string id              # unique object id
string label           # display name
string parent          # object-tree parent id, "" = root
uint8 STATE_ACTIVE = 0
uint8 STATE_DEACTIVATED = 1
uint8 STATE_IDLE = 2
uint8 state            # active / deactivated / idle (alive but not drawn)
bool has_geometry      # false = no geometry change in this snapshot
visualization_msgs/Marker geometry # RViz-style marker (when has_geometry)
