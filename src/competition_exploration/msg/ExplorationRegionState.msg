uint8 FREE_EXPLORE=0
uint8 ROOM_LOCKED=1
uint8 TOPOLOGY_HOLD=2

std_msgs/Header header
uint8 state
uint64 constraint_epoch
int32 floor_id
int32 current_region_id
int32 locked_region_id
int32[] completed_room_ids
uint32 raw_candidate_count
uint32 allowed_candidate_count
uint32 room_frontier_count
float64 effective_remaining_gain
uint32 completion_confirm_count
bool topology_valid
