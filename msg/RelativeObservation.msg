# T_sensor(start)_sensor(end), x/y in metres and yaw in radians.
# Covariance is row-major 3x3 additive x/y/yaw in start sensor coordinates.
# No instantaneous twist conversion; explicit producer identity and epoch.
builtin_interfaces/Time start_stamp
builtin_interfaces/Time end_stamp
uint64 timeline_epoch
uint64 source_generation
string sensor_frame
string reference_frame
string evidence_stream
uint64 evidence_epoch
uint64 evidence_sequence
float64[3] delta
float64[9] covariance
