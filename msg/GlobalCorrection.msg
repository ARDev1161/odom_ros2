# Revision-tagged global alignment event, not a new local observation.
uint8 INITIALIZED=0
uint8 FILTERED=1
uint8 POSITION_ONLY=2
uint8 RELOCALIZED=3
uint8 RESET=4
uint8 LOCAL_HISTORY_INVALIDATED=5
builtin_interfaces/Time stamp
uint64 timeline_epoch
uint64 revision
uint8 kind
string map_frame
string odom_frame
bool has_previous
geometry_msgs/Transform previous
bool has_current
geometry_msgs/Transform current
