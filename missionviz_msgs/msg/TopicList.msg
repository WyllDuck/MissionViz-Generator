# Reserved per-object subtopic /mviz/objects/<id>/topics: the list of topic
# paths connected to the object at this time (the "network" membership).
# Published as a time series of FULL lists (snapshots, never deltas):
#   - EVERY change of the object's subscriptions during the recording must
#     be recorded as a new message at the change timestamp.
#   - The active list at time t is the latest message at or before t;
#     before the first message the object has no subscriptions.
#   - An empty list means the object has no subscriptions from that time on.
#   - Re-recording an identical list is redundant and not allowed.
# A topic path may appear in several objects' lists (topics are not owned
# via their path structure).
std_msgs/Header header # header.stamp = sample time (absolute)
string[] topics        # full topic paths, e.g. /telecom/link_quality
