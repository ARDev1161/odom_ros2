# Planar state masks are x,y,yaw,vx,vy,wz (NOT ROS covariance row order).
builtin_interfaces/Time stamp
builtin_interfaces/Time estimate_stamp
string backend
uint64 timeline_epoch
uint64 config_revision
bool local_valid
bool global_valid
bool clock_fault
bool prediction_held
bool trajectory_gap
bool pose_covariance_available
bool twist_covariance_available
bool has_planar_observability
bool[6] physical_axes
bool[6] supported_axes
uint32 physical_rank
uint32 supported_rank
string[<=64] source_ids
uint64[<=64] source_generations

# Global revision changes independently of the local estimate stamp.
bool has_global_revision
uint64 global_revision
bool has_global_anchor
builtin_interfaces/Time global_anchor_stamp
bool[3] global_observed_axes
bool has_global_heading
builtin_interfaces/Time global_heading_stamp
bool global_tf_current
