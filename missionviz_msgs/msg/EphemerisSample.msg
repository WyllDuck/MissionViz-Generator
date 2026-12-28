std_msgs/Header header
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 acceleration
# Attitude of the object's body frame relative to `frame` (the same frame the
# position/velocity/acceleration vectors are expressed in: ECEF, ICRF or TEME).
# Full mirror of RelativeState's attitude fields. Module/wire quaternion rows
# are [w, x, y, z]; the ROS field itself is geometry_msgs/Quaternion (x,y,z,w).
# Identity (w=1) when the generator supplies no attitude.
geometry_msgs/Quaternion orientation
float64[3] angular_velocity    # body angular velocity, rad/s
float64[36] covariance         # row-major 6x6 state covariance
uint8 FRAME_ICRF = 0
uint8 FRAME_ECEF = 1
uint8 FRAME_TEME = 2
uint8 frame
uint8 TIME_UTC = 0
uint8 TIME_TAI = 1
uint8 TIME_GPS = 2
uint8 time_system
string center_body
string propagator
string object_id
