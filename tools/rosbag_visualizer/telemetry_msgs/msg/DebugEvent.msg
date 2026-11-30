# Optional /aic_debug/events payload. JSON keeps the schema extensible while
# structured fields cover the common numerical cases.
std_msgs/Header header
string event_type
string severity               # info / warning / critical
string message
string metrics_json
float64 value
