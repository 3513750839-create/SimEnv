uint8 STATE_TENTATIVE=0
uint8 STATE_CONFIRMED=1
uint8 STATE_STALE=2

uint8 ROLE_REGION_BOUNDARY=0
uint8 ROLE_INTERNAL=1

uint8 KIND_DOORWAY=0
uint8 KIND_NARROW_PASSAGE=1
uint8 KIND_MAIN_ENTRANCE=2

uint32 id
int32 floor_id
geometry_msgs/Pose pose
geometry_msgs/Point start
geometry_msgs/Point end
float32 normal_yaw
float32 width
uint8 state
uint8 role
uint8 kind
int32 upstream_region_id
int32 downstream_region_id
int32 virtual_region_id
float32 confidence
time first_seen
time last_seen
