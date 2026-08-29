uint8 TYPE_REAL=0
uint8 TYPE_VIRTUAL=1

uint8 REGION_ROOM=0
uint8 REGION_COMMON=1
# ROOT uses region_type=2. It is intentionally documented as a comment rather
# than a ROS constant so existing RegionGraph subscribers keep the same MD5.

uint8 EXPLORATION_UNKNOWN=0
uint8 EXPLORATION_ACTIVE=1
uint8 EXPLORATION_COMPLETE=2

int32 region_id
uint8 type
uint8 region_type
float32 area
geometry_msgs/Point centroid
uint32 parent_portal_id
uint8 exploration_state
float32 confidence
