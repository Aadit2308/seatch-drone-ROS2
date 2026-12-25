# Published for every drone by fleet_manager.
string name
string state          # READY FLYING HOLDING RETURNING LANDED FAILED
string detail
geometry_msgs/Point position
float32 yaw
float32 speed
float32 altitude_agl
float32 battery       # percent
float32 link_quality  # 0..1
float32 latency_ms
float32 packet_loss   # 0..1
bool has_goal
geometry_msgs/Point goal
float32 progress      # 0..1 of the current leg
