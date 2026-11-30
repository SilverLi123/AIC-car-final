# Optional /aic_debug/mux payload.
std_msgs/Header header
string active_input         # stop / detection / avoid / follower / none
float32 output_linear
float32 output_angular
string[] input_names
float32[] input_linear
float32[] input_angular
float32[] input_age
uint8[] input_priority
uint32 switch_count
