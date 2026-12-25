uint8 GROUNDED=0
uint8 PLANNING=1
uint8 FLYING=2
uint8 ARRIVED=3
uint8 LANDING=4
uint8 HOLDING=5
uint8 NO_PATH=6
uint32 command_id
uint8 state
bool has_goal
geometry_msgs/Point goal     # the point really used, after moving it clear of obstacles
float32 remaining
float32 total
float32 altitude_agl
