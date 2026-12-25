uint8 GOTO=0
uint8 HOLD=1
uint8 LAND=2          # land at the nearest safe spot
uint8 GOTO_LAND=3     # fly to target, then land there
uint32 id
uint8 command
geometry_msgs/Point target   # z = height above ground in metres
