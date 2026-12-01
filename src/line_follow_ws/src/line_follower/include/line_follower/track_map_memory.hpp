#ifndef LINE_FOLLOWER_TRACK_MAP_MEMORY_HPP_
#define LINE_FOLLOWER_TRACK_MAP_MEMORY_HPP_

namespace line_follower {

enum class TrackMapType : int {
  NONE = 0,
  FORK = 1,
  RING = 2,
};

inline const char * map_type_name(TrackMapType t)
{
  switch (t) {
    case TrackMapType::FORK: return "FORK";
    case TrackMapType::RING: return "RING";
    case TrackMapType::NONE:
    default:                 return "NONE";
  }
}

struct TrackMapInput {
  double total_dist_m{0.0};
  double unwrapped_yaw_rad{0.0};
  double linear_speed_mps{0.0};
  double angular_z_rps{0.0};
  bool det_right_active{false};
  int det_turn_dir{0};  // +1 left, -1 right, 0 none
  bool red_avoid_active{false};
  bool line_lost{false};
  bool t_merge_triggered{false};
  bool t_merge_completed{false};
};

struct TrackMapSnapshot {
  TrackMapType map_type{TrackMapType::NONE};
  const char * segment_name{"UNKNOWN"};
  const char * branch_name{"UNKNOWN"};
  int lap_index{1};
  int yellow_seen_count{0};

  double lap_dist_m{0.0};
  double calibrated_lap_dist_m{0.0};
  double lap_yaw_deg{0.0};

  double window_dist_m{0.0};
  double window_net_dyaw_deg{0.0};
  double window_monotonicity{0.0};
  double window_curvature_inv_m{0.0};
  double window_avoid_ratio{0.0};

  double dist_to_next_landmark_m{0.0};
  const char * next_landmark_name{"none"};
  double dist_to_finish_m{99.0};

  // Unified upstream advisories consumed by FinishStopController, LineLostRecovery, and DynamicSpeedPlanner.
  double expected_curvature_inv_m{0.0};
  double next_landmark_target_speed_mps{0.72};
  double recommended_speed_mps{0.72};

  bool pre_slowdown_advisory{false};
  double pre_slowdown_target_speed_ratio{1.0};
  double finish_zone_likelihood{0.0};
  bool in_digit_zone{false};
  bool arm_tmerge{false};

  int lost_line_recovery_hint_dir{0};  // -1 right, +1 left, 0 neutral
  int red_avoid_curve_bias_dir{0};     // -1 right, +1 left, 0 neutral
};

}  // namespace line_follower

#endif  // LINE_FOLLOWER_TRACK_MAP_MEMORY_HPP_
