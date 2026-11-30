# Optional /aic_debug/digit payload.
std_msgs/Header header
# One entry per published candidate (post-NMS), not internal pre-NMS data
string[] candidate_labels
float32[] candidate_confidences
float32[] candidate_cx
float32[] candidate_cy
float32[] candidate_w
float32[] candidate_h
# Controller-side association and voting
uint32[] track_ids
string[] track_labels
float32[] track_shares
int32 winner_digit
float32 winner_confidence
float32 winner_share
string decision            # none / turn / skip / rollover
string reject_reason
float32 x_diff
float32 y_diff
float32 turn_linear
float32 turn_angular
bool ring_handover_active
float64 odom_handover_distance
