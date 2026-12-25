string state                 # READY RUNNING PAUSED SUCCESS FAILED
string mode                  # search or manual
float32 elapsed
float32 time_limit
uint32 survivors_total
geometry_msgs/Point[] survivors_found
float32 coverage             # 0..1
float32 completion           # 0..1
uint32 destinations_completed
bool[] cells
