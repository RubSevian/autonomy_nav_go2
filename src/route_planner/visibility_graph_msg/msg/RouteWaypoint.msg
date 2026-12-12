# A single ordered FAR decision. Inactive decisions revoke the entire route.
bool active
string session_id
uint64 observed_ns
builtin_interfaces/Time goal_stamp
uint64 goal_revision
uint64 waypoint_revision
geometry_msgs/PointStamped waypoint
