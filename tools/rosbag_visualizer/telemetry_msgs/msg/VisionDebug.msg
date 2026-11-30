# Optional /aic_debug/vision payload. Published at a bounded rate; default off.
std_msgs/Header header
uint32 frame_seq
# ROI in pixels
uint32 roi_x
uint32 roi_y
uint32 roi_width
uint32 roi_height
# Road / line sampling
float32 near_x_px
float32 far_x_px
float32 near_error
float32 far_error
float32 target_x_px
float32 target_y_px
float32 curve_level
bool reverse_curve
# Colour gate statistics (normalized area)
float32 yellow_area_ratio
bool yellow_detected
float32 red_area_ratio
uint32 red_contour_count
float32 red_bottom_ratio
bool red_in_corridor
float32 red_risk
int8 red_side
# Debug-image availability / latency
bool debug_image_published
float32 processing_ms
