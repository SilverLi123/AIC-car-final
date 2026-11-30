# Optional /aic_debug/map payload.
std_msgs/Header header
string map_name
float64 odom_distance
uint32 yellow_count
string tjunction_state        # inactive / armed / active / done
bool tjunction_done
float32 curve_preview_weight
float32 target_curvature
float32 sharp_curve_score
string branch_hint            # left / right / unknown (offline analysis only)
float32[] curve_window_deg
