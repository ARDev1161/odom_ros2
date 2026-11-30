# Explicit map-relative SE(2) observation; not fed into the local filter.
# position_only: covariance 2x2 xy, orientation ignored.
# full pose: covariance 3x3 x,y,yaw in map axes, planar orientation required.
builtin_interfaces/Time stamp
uint64 timeline_epoch
string<=128 evidence_stream
uint64 evidence_epoch
uint64 evidence_sequence
string<=128 map_frame
string<=128 sensor_frame
bool position_only
geometry_msgs/Pose pose
float64[<=9] covariance
