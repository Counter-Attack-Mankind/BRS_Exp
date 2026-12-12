int32 FORWARD=0
int32 REVERSE=1

int32 id
int32 path_gen
float64 path_s
float64 current_speed
bool pose_valid
geometry_msgs/Pose2D pose
time pose_stamp
bool pose_fresh
bool steering_valid
bool steering_estimated
float64 steering_angle
bool parked_in_slot
int32 mode
int32 mission_phase
int32 action
int32 blocker_id
string blocker_reason
bool loaded
float64 slot_departure_clear_s
bool departed_source_slot
geometry_msgs/Pose2D[] path
uint8[] path_types

