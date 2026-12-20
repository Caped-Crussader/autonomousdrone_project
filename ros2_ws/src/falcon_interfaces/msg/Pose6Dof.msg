std_msgs/Header header             # stamped on receipt (SDK has no timestamps); frame_id = "pad_map"
uint64 seq                       # sensor frame counter
bool valid                       # always true on real hardware; do not use for logic
float64 x                         # sensor pose in pad map frame M (T_M<-S), metres
float64 y
float64 z
float64 qw                        # orientation of S in M, w,x,y,z
float64 qx
float64 qy
float64 qz
float32 var_x
float32 var_y
float32 var_z
float32 var_h
float32 var_p
float32 var_r
