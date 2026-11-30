# Optional /aic_debug/control payload.
std_msgs/Header header
string track_state
float32 target_speed
float32 linear_cmd
float32 angular_cmd
float32 odom_linear
float32 odom_angular
float32 error
float32 error_derivative
float32 kp
float32 kd
# Red avoidance internals
bool red_active
int8 red_side
float32 red_risk
float32 red_repulsion
float32 red_yaw_limit
float32 red_speed_limit
# Braking / stop
bool stop_active
bool reverse_brake_active
float32 reverse_speed
float32 brake_elapsed
