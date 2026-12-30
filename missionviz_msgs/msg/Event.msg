# One mission event. Published one message per event on /mviz/events
# (echo-able with `rostopic echo /mviz/events`).
std_msgs/Header header # header.stamp = event time (absolute)
float64 t              # s since recording epoch (convenience copy)
string name            # e.g. liftoff, staging, SECO
string kind            # e.g. imported | derived (timeline sublevel)
# Styling, defined per event but consistent per kind group (enforced by the
# EventStyleRule): all events of the same kind must share the same non-empty
# shape and color values. "" = not specified (the app default applies).
string shape          # circle|square|triangle|diamond|star|cross|pentagon|hexagon
string color          # CSS hex color, e.g. "#ff9500" or "#ff950080" (#rrggbb[aa])
# Optional event location, assigned as one of the two position messages:
#   position_kind=1 -> `ephemeris` (absolute Cartesian state)
#   position_kind=2 -> `relative`  (local position in a TF reference frame)
# position_kind=0 -> no location.
uint8 POSITION_NONE = 0
uint8 POSITION_EPHEMERIS = 1
uint8 POSITION_RELATIVE = 2
uint8 position_kind
missionviz_msgs/EphemerisSample ephemeris
missionviz_msgs/RelativeState relative
