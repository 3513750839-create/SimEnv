uint8 POLICY_FRONTIER=0
uint8 POLICY_COMMON_BOUNDARY=1
uint8 POLICY_ROOM_APPROACH=2
uint8 POLICY_ROOM_RETURN=3

geometry_msgs/Pose pose
geometry_msgs/Point frontier_anchor
geometry_msgs/Vector3 frontier_normal
uint64 frontier_id
uint64 cluster_id
float64 local_gain
int32 map_cost
int32 viewpoint_region_id
int32 target_region_id

# Deprecated wire-compatibility fields. The removed COMMON boundary policy no
# longer generates or consumes these values; NBV deliberately ignores them.
uint8 policy_type
float64 policy_score
uint32 policy_boundary_id
float64 policy_boundary_progress
uint32 policy_portal_id
