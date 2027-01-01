# Link record: the address of an object's active generated position topic.
# Published as a TIME SERIES of full records on the reserved per-object
# subtopic /mviz/objects/<id>/position (one message per link change):
#   - EVERY change of the object's position topic during the recording must
#     be recorded as a new message at the change timestamp.
#   - The active link at time t is the latest message at or before t;
#     before the first message the object has no position.
#   - topic="" means the object has no position from that time on.
#   - Re-recording an identical address is redundant and not allowed;
#     message times must be non-decreasing.
# The referenced topic is a generated position topic stored under
# /mviz/position/<id>[/n] (missionviz_msgs/EphemerisSample or
# missionviz_msgs/RelativeState series), declared in /mviz/meta with a full
# TopicInfo entry. Mid-stream position kind / reference frame changes are
# expressed as new records pointing at a different generated topic.
std_msgs/Header header # header.stamp = change time (absolute)
string topic           # full address of the active position topic, "" = none
