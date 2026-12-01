#ifndef LINE_FOLLOWER_RING_MAP_MEMORY_HPP_
#define LINE_FOLLOWER_RING_MAP_MEMORY_HPP_

#include <algorithm>
#include <cmath>
#include <deque>

#include "line_follower/track_map_memory.hpp"

namespace line_follower {

enum class RingSegment : int {
  UNKNOWN = 0,
  START_CORRIDOR = 1,
  PAIR1_DIGIT_ZONE = 2,
  ROUNDABOUT_1_LOOP = 3,
  PAIR2_EXIT_ZONE = 4,
  LEFT_STRAIGHT = 5,
  TOP_ARCH_UTURN = 6,
  PAIR3_DIGIT_ZONE = 7,
  ROUNDABOUT_2_LOOP = 8,
  PAIR4_DIGIT_ZONE = 9,
  FINISH_APPROACH = 10,
};

enum class RingArcChoice : int {
  UNKNOWN = 0,
  LEFT_ARC = 1,
  RIGHT_ARC = 2,
};

inline const char * ring_segment_name(RingSegment seg)
{
  switch (seg) {
    case RingSegment::START_CORRIDOR:    return "START_CORRIDOR";
    case RingSegment::PAIR1_DIGIT_ZONE:  return "PAIR1_DIGIT_ZONE";
    case RingSegment::ROUNDABOUT_1_LOOP: return "ROUNDABOUT_1_LOOP";
    case RingSegment::PAIR2_EXIT_ZONE:   return "PAIR2_EXIT_ZONE";
    case RingSegment::LEFT_STRAIGHT:     return "LEFT_STRAIGHT";
    case RingSegment::TOP_ARCH_UTURN:    return "TOP_ARCH_UTURN";
    case RingSegment::PAIR3_DIGIT_ZONE:  return "PAIR3_DIGIT_ZONE";
    case RingSegment::ROUNDABOUT_2_LOOP: return "ROUNDABOUT_2_LOOP";
    case RingSegment::PAIR4_DIGIT_ZONE:  return "PAIR4_DIGIT_ZONE";
    case RingSegment::FINISH_APPROACH:   return "FINISH_APPROACH";
    case RingSegment::UNKNOWN:
    default:                             return "UNKNOWN";
  }
}

inline const char * ring_arc_name(RingArcChoice arc)
{
  switch (arc) {
    case RingArcChoice::LEFT_ARC:  return "LEFT_ARC";
    case RingArcChoice::RIGHT_ARC: return "RIGHT_ARC";
    case RingArcChoice::UNKNOWN:
    default:                       return "UNKNOWN";
  }
}

struct RingMapConfig {
  // Real-track landmark intervals calibrated from Ring V7 ROS bag (2 laps):
  //   Y1: ~0.25m (optional), Pair 1: ~0.55m, Roundabout 1: 0.85..2.25m,
  //   Pair 2: ~2.42m, Y2: ~2.66m, Left Straight: 2.85..4.15m,
  //   Top 180-deg Arch: 4.15..6.05m (Y3: ~6.09m), Pair 3: ~6.40m,
  //   Roundabout 2: 6.65..8.75m, Pair 4: ~9.16m, Finish Y4/END: ~10.07m.
  double pair1_start_m{0.42};
  double r1_start_m{0.85};
  double pair2_start_m{2.25};
  double left_straight_start_m{2.85};
  double top_arch_start_m{4.15};
  double pair3_start_m{6.05};
  double r2_start_m{6.65};
  double pair4_start_m{8.75};
  double finish_approach_start_m{9.00};
  double finish_nominal_lap_dist_m{10.07};

  double yellow_soft_anchor1_m{0.25};
  double yellow_soft_anchor2_m{2.66};
  double yellow_soft_anchor3_m{6.09};
  double yellow_soft_calibration_max_shift_m{0.28};

  double pre_slowdown_lead_m{0.45};
  double finish_approach_lead_m{1.15};
  double ring_buffer_span_m{1.10};
  double ntp_jump_reject_m{0.50};
};

class RingMapMemory {
public:
  explicit RingMapMemory(const RingMapConfig & config = RingMapConfig{})
  : config_(config)
  {
    reset_lap(0.0, 0.0, false);
  }

  void set_config(const RingMapConfig & config) { config_ = config; }
  const RingMapConfig & config() const { return config_; }

  void reset_lap(double total_dist_m, double unwrapped_yaw_rad, bool increment_lap = true)
  {
    if (increment_lap && initialized_) {
      lap_index_ += 1;
    } else if (!initialized_) {
      lap_index_ = 1;
    }
    initialized_ = true;
    lap_start_raw_dist_m_ = total_dist_m;
    last_raw_dist_m_ = total_dist_m;
    rel_lap_dist_m_ = 0.0;
    lap_start_yaw_rad_ = unwrapped_yaw_rad;
    last_sample_dist_m_ = 0.0;
    last_sample_yaw_rad_ = unwrapped_yaw_rad;
    yellow_cal_offset_m_ = 0.0;
    yellow_seen_count_ = 0;
    cal_mask_ = 0;

    segment_ = RingSegment::START_CORRIDOR;
    r1_arc_ = RingArcChoice::UNKNOWN;
    r2_arc_ = RingArcChoice::UNKNOWN;

    history_.clear();
    history_.push_back(Sample{0.0, unwrapped_yaw_rad, false});

    snapshot_ = TrackMapSnapshot{};
    snapshot_.map_type = TrackMapType::RING;
    snapshot_.lap_index = lap_index_;
    snapshot_.segment_name = ring_segment_name(segment_);
    snapshot_.branch_name = "R1:UNK|R2:UNK";
    snapshot_.next_landmark_name = "pair1";
    snapshot_.dist_to_next_landmark_m = config_.pair1_start_m;
    snapshot_.dist_to_finish_m = config_.finish_nominal_lap_dist_m;
    snapshot_.recommended_speed_mps = 0.72;
    snapshot_.next_landmark_target_speed_mps = 0.44;
  }

  void on_yellow_line(int yellow_count, double total_dist_m)
  {
    if (!initialized_) {
      reset_lap(total_dist_m, 0.0, false);
    }
    update_rel_dist(total_dist_m);
    yellow_seen_count_ = std::max(yellow_seen_count_, yellow_count);
    const double raw_s = rel_lap_dist_m_;
    const double est_s = raw_s + yellow_cal_offset_m_;

    // Nearest unused topological yellow anchor with bounded drift correction.
    double anchor = -1.0;
    if (std::abs(est_s - config_.yellow_soft_anchor1_m) <= 0.45 &&
        yellow_count <= 2 && !(cal_mask_ & 1))
    {
      anchor = config_.yellow_soft_anchor1_m;
      cal_mask_ |= 1;
    } else if (std::abs(est_s - config_.yellow_soft_anchor2_m) <= 0.45 && !(cal_mask_ & 2)) {
      anchor = config_.yellow_soft_anchor2_m;
      cal_mask_ |= 2;
    } else if (std::abs(est_s - config_.yellow_soft_anchor3_m) <= 0.55 && !(cal_mask_ & 4)) {
      anchor = config_.yellow_soft_anchor3_m;
      cal_mask_ |= 4;
    }

    if (anchor >= 0.0) {
      const double target_offset = std::clamp(
        anchor - raw_s,
        -config_.yellow_soft_calibration_max_shift_m,
        config_.yellow_soft_calibration_max_shift_m);
      yellow_cal_offset_m_ = target_offset;
    }
  }

  const TrackMapSnapshot & update(const TrackMapInput & in)
  {
    if (!initialized_) {
      reset_lap(in.total_dist_m, in.unwrapped_yaw_rad, false);
    }

    update_rel_dist(in.total_dist_m);
    const double s_raw = rel_lap_dist_m_;
    const double s_cal = std::max(0.0, s_raw + yellow_cal_offset_m_);
    const double ds = s_raw - last_sample_dist_m_;
    const double lap_yaw_deg =
      (in.unwrapped_yaw_rad - lap_start_yaw_rad_) * 57.29577951308232;

    if (history_.empty() || ds >= 0.025) {
      history_.push_back(Sample{s_raw, in.unwrapped_yaw_rad, in.red_avoid_active});
      last_sample_dist_m_ = s_raw;
      last_sample_yaw_rad_ = in.unwrapped_yaw_rad;
      while (history_.size() > 2U && (s_raw - history_.front().lap_dist_m) > config_.ring_buffer_span_m) {
        history_.pop_front();
      }
    }

    // Window kinematics over last ~0.60m for roundabout direction & monotonicity checks.
    const WindowStats win = recent_window_stats(0.60);

    // Infer Ring roundabout branch choices from digit turns or yaw signatures.
    if (s_cal >= config_.pair1_start_m && s_cal <= config_.r1_start_m + 0.55) {
      if (in.det_turn_dir != 0) {
        r1_arc_ = (in.det_turn_dir > 0) ? RingArcChoice::LEFT_ARC : RingArcChoice::RIGHT_ARC;
      } else if (r1_arc_ == RingArcChoice::UNKNOWN && std::abs(win.net_dyaw_deg) >= 18.0) {
        r1_arc_ = (win.net_dyaw_deg > 0.0) ? RingArcChoice::LEFT_ARC : RingArcChoice::RIGHT_ARC;
      }
    }
    if (s_cal >= config_.pair3_start_m && s_cal <= config_.r2_start_m + 0.70) {
      if (in.det_turn_dir != 0) {
        r2_arc_ = (in.det_turn_dir > 0) ? RingArcChoice::LEFT_ARC : RingArcChoice::RIGHT_ARC;
      } else if (r2_arc_ == RingArcChoice::UNKNOWN &&
                 s_cal >= config_.r2_start_m + 0.25 &&
                 std::abs(win.net_dyaw_deg) >= 18.0)
      {
        r2_arc_ = (win.net_dyaw_deg > 0.0) ? RingArcChoice::LEFT_ARC : RingArcChoice::RIGHT_ARC;
      }
    }

    // Topological segment state machine (monotonically bounded by calibrated distance + yaw checks).
    if (s_cal >= config_.finish_approach_start_m) {
      segment_ = RingSegment::FINISH_APPROACH;
    } else if (s_cal >= config_.pair4_start_m) {
      segment_ = RingSegment::PAIR4_DIGIT_ZONE;
    } else if (s_cal >= config_.r2_start_m) {
      segment_ = RingSegment::ROUNDABOUT_2_LOOP;
    } else if (s_cal >= config_.pair3_start_m) {
      segment_ = RingSegment::PAIR3_DIGIT_ZONE;
    } else if (s_cal >= config_.top_arch_start_m) {
      segment_ = RingSegment::TOP_ARCH_UTURN;
    } else if (s_cal >= config_.left_straight_start_m) {
      segment_ = RingSegment::LEFT_STRAIGHT;
    } else if (s_cal >= config_.pair2_start_m) {
      segment_ = RingSegment::PAIR2_EXIT_ZONE;
    } else if (s_cal >= config_.r1_start_m) {
      segment_ = RingSegment::ROUNDABOUT_1_LOOP;
    } else if (s_cal >= config_.pair1_start_m) {
      segment_ = RingSegment::PAIR1_DIGIT_ZONE;
    } else {
      segment_ = RingSegment::START_CORRIDOR;
    }

    snapshot_.map_type = TrackMapType::RING;
    snapshot_.lap_index = lap_index_;
    snapshot_.yellow_seen_count = yellow_seen_count_;
    snapshot_.segment_name = ring_segment_name(segment_);
    snapshot_.branch_name = branch_label();
    snapshot_.lap_dist_m = s_raw;
    snapshot_.calibrated_lap_dist_m = s_cal;
    snapshot_.lap_yaw_deg = lap_yaw_deg;

    snapshot_.window_dist_m = win.dist_m;
    snapshot_.window_net_dyaw_deg = win.net_dyaw_deg;
    snapshot_.window_monotonicity = win.monotonicity;
    snapshot_.window_curvature_inv_m = win.curvature_inv_m;
    snapshot_.window_avoid_ratio = win.avoid_ratio;
    snapshot_.arm_tmerge = false;

    update_advisories(s_cal, in);
    return snapshot_;
  }

  const TrackMapSnapshot & snapshot() const { return snapshot_; }

private:
  struct Sample {
    double lap_dist_m{0.0};
    double yaw_rad{0.0};
    bool avoid_active{false};
  };

  struct WindowStats {
    double dist_m{0.0};
    double net_dyaw_deg{0.0};
    double monotonicity{0.0};
    double curvature_inv_m{0.0};
    double avoid_ratio{0.0};
  };

  RingMapConfig config_{};
  bool initialized_{false};
  int lap_index_{1};
  double lap_start_raw_dist_m_{0.0};
  double last_raw_dist_m_{0.0};
  double rel_lap_dist_m_{0.0};
  double lap_start_yaw_rad_{0.0};
  double last_sample_dist_m_{0.0};
  double last_sample_yaw_rad_{0.0};
  double yellow_cal_offset_m_{0.0};
  int yellow_seen_count_{0};
  int cal_mask_{0};

  RingSegment segment_{RingSegment::START_CORRIDOR};
  RingArcChoice r1_arc_{RingArcChoice::UNKNOWN};
  RingArcChoice r2_arc_{RingArcChoice::UNKNOWN};
  std::deque<Sample> history_{};
  TrackMapSnapshot snapshot_{};

  void update_rel_dist(double total_dist_m)
  {
    const double delta = total_dist_m - last_raw_dist_m_;
    if (delta >= 0.0 && delta <= config_.ntp_jump_reject_m) {
      rel_lap_dist_m_ += delta;
    }
    last_raw_dist_m_ = total_dist_m;
  }

  const char * branch_label() const
  {
    if (r1_arc_ == RingArcChoice::LEFT_ARC && r2_arc_ == RingArcChoice::LEFT_ARC) {
      return "R1:L|R2:L";
    }
    if (r1_arc_ == RingArcChoice::LEFT_ARC && r2_arc_ == RingArcChoice::RIGHT_ARC) {
      return "R1:L|R2:R";
    }
    if (r1_arc_ == RingArcChoice::RIGHT_ARC && r2_arc_ == RingArcChoice::LEFT_ARC) {
      return "R1:R|R2:L";
    }
    if (r1_arc_ == RingArcChoice::RIGHT_ARC && r2_arc_ == RingArcChoice::RIGHT_ARC) {
      return "R1:R|R2:R";
    }
    if (r1_arc_ == RingArcChoice::LEFT_ARC) {
      return "R1:L|R2:UNK";
    }
    if (r1_arc_ == RingArcChoice::RIGHT_ARC) {
      return "R1:R|R2:UNK";
    }
    return "R1:UNK|R2:UNK";
  }

  WindowStats recent_window_stats(double span_m) const
  {
    WindowStats st{};
    if (history_.size() < 2U) {
      return st;
    }
    const std::size_t end_idx = history_.size() - 1U;
    std::size_t start_idx = end_idx;
    while (start_idx > 0U && (history_[end_idx].lap_dist_m - history_[start_idx].lap_dist_m) < span_m) {
      --start_idx;
    }
    const double dist = history_[end_idx].lap_dist_m - history_[start_idx].lap_dist_m;
    if (dist <= 1e-4) {
      return st;
    }
    const double net_rad = history_[end_idx].yaw_rad - history_[start_idx].yaw_rad;
    double abs_sum = 0.0;
    int avoid_cnt = 0;
    int total_cnt = 0;
    for (std::size_t k = start_idx + 1U; k <= end_idx; ++k) {
      abs_sum += std::abs(history_[k].yaw_rad - history_[k - 1U].yaw_rad);
      if (history_[k].avoid_active) {
        avoid_cnt++;
      }
      total_cnt++;
    }
    st.dist_m = dist;
    st.net_dyaw_deg = net_rad * 57.29577951308232;
    st.monotonicity = (abs_sum > 1e-4) ? std::clamp(std::abs(net_rad) / abs_sum, 0.0, 1.0) : 0.0;
    st.curvature_inv_m = std::abs(net_rad) / dist;
    st.avoid_ratio = (total_cnt > 0) ? (static_cast<double>(avoid_cnt) / total_cnt) : 0.0;
    return st;
  }

  void update_advisories(double s_cal, const TrackMapInput & in)
  {
    snapshot_.pre_slowdown_advisory = false;
    snapshot_.pre_slowdown_target_speed_ratio = 1.0;
    snapshot_.finish_zone_likelihood = 0.0;
    snapshot_.in_digit_zone = false;
    snapshot_.lost_line_recovery_hint_dir = 0;
    snapshot_.red_avoid_curve_bias_dir = 0;
    snapshot_.dist_to_finish_m = std::max(0.0, config_.finish_nominal_lap_dist_m - s_cal);

    switch (segment_) {
      case RingSegment::START_CORRIDOR:
        snapshot_.next_landmark_name = "pair1";
        snapshot_.dist_to_next_landmark_m = std::max(0.0, config_.pair1_start_m - s_cal);
        snapshot_.expected_curvature_inv_m = 0.05;
        snapshot_.recommended_speed_mps = 0.72;
        snapshot_.next_landmark_target_speed_mps = 0.44;
        break;
      case RingSegment::PAIR1_DIGIT_ZONE:
        snapshot_.in_digit_zone = true;
        snapshot_.next_landmark_name = "roundabout1";
        snapshot_.dist_to_next_landmark_m = std::max(0.0, config_.r1_start_m - s_cal);
        snapshot_.expected_curvature_inv_m = 0.65;
        snapshot_.recommended_speed_mps = 0.48;
        snapshot_.next_landmark_target_speed_mps = 0.48;
        snapshot_.pre_slowdown_advisory = true;
        snapshot_.pre_slowdown_target_speed_ratio = 0.78;
        break;
      case RingSegment::ROUNDABOUT_1_LOOP: {
        snapshot_.next_landmark_name = "pair2";
        snapshot_.dist_to_next_landmark_m = std::max(0.0, config_.pair2_start_m - s_cal);
        snapshot_.expected_curvature_inv_m = 1.45;
        snapshot_.recommended_speed_mps = 0.56;
        snapshot_.next_landmark_target_speed_mps = 0.46;
        const int arc_bias = (r1_arc_ == RingArcChoice::RIGHT_ARC) ? 1 : -1;
        snapshot_.red_avoid_curve_bias_dir = arc_bias;
        snapshot_.lost_line_recovery_hint_dir =
          (std::abs(snapshot_.window_net_dyaw_deg) >= 12.0) ?
          ((snapshot_.window_net_dyaw_deg > 0.0) ? 1 : -1) : arc_bias;
        break;
      }
      case RingSegment::PAIR2_EXIT_ZONE:
        snapshot_.in_digit_zone = true;
        snapshot_.next_landmark_name = "left_straight";
        snapshot_.dist_to_next_landmark_m = std::max(0.0, config_.left_straight_start_m - s_cal);
        snapshot_.expected_curvature_inv_m = 0.85;
        snapshot_.recommended_speed_mps = 0.50;
        snapshot_.next_landmark_target_speed_mps = 0.68;
        break;
      case RingSegment::LEFT_STRAIGHT:
        snapshot_.next_landmark_name = "top_arch";
        snapshot_.dist_to_next_landmark_m = std::max(0.0, config_.top_arch_start_m - s_cal);
        snapshot_.expected_curvature_inv_m = 0.10;
        snapshot_.recommended_speed_mps = 0.74;
        snapshot_.next_landmark_target_speed_mps = 0.50;
        if (snapshot_.dist_to_next_landmark_m <= config_.pre_slowdown_lead_m) {
          snapshot_.pre_slowdown_advisory = true;
          snapshot_.pre_slowdown_target_speed_ratio = 0.82;
        }
        break;
      case RingSegment::TOP_ARCH_UTURN:
        snapshot_.next_landmark_name = "pair3";
        snapshot_.dist_to_next_landmark_m = std::max(0.0, config_.pair3_start_m - s_cal);
        snapshot_.expected_curvature_inv_m = 1.40;
        snapshot_.recommended_speed_mps = 0.54;
        snapshot_.next_landmark_target_speed_mps = 0.44;
        snapshot_.red_avoid_curve_bias_dir = -1;
        snapshot_.lost_line_recovery_hint_dir = -1;
        break;
      case RingSegment::PAIR3_DIGIT_ZONE:
        snapshot_.in_digit_zone = true;
        snapshot_.next_landmark_name = "roundabout2";
        snapshot_.dist_to_next_landmark_m = std::max(0.0, config_.r2_start_m - s_cal);
        snapshot_.expected_curvature_inv_m = 0.70;
        snapshot_.recommended_speed_mps = 0.48;
        snapshot_.next_landmark_target_speed_mps = 0.48;
        snapshot_.pre_slowdown_advisory = true;
        snapshot_.pre_slowdown_target_speed_ratio = 0.78;
        break;
      case RingSegment::ROUNDABOUT_2_LOOP: {
        snapshot_.next_landmark_name = "pair4";
        snapshot_.dist_to_next_landmark_m = std::max(0.0, config_.pair4_start_m - s_cal);
        snapshot_.expected_curvature_inv_m = 1.45;
        snapshot_.recommended_speed_mps = 0.56;
        snapshot_.next_landmark_target_speed_mps = 0.46;
        const int arc_bias = (r2_arc_ == RingArcChoice::RIGHT_ARC) ? 1 : -1;
        snapshot_.red_avoid_curve_bias_dir = arc_bias;
        snapshot_.lost_line_recovery_hint_dir =
          (std::abs(snapshot_.window_net_dyaw_deg) >= 12.0) ?
          ((snapshot_.window_net_dyaw_deg > 0.0) ? 1 : -1) : arc_bias;
        break;
      }
      case RingSegment::PAIR4_DIGIT_ZONE:
        snapshot_.in_digit_zone = true;
        snapshot_.next_landmark_name = "finish";
        snapshot_.dist_to_next_landmark_m = snapshot_.dist_to_finish_m;
        snapshot_.expected_curvature_inv_m = 0.45;
        snapshot_.recommended_speed_mps = 0.50;
        snapshot_.next_landmark_target_speed_mps = 0.34;
        snapshot_.pre_slowdown_advisory = true;
        snapshot_.pre_slowdown_target_speed_ratio = 0.80;
        break;
      case RingSegment::FINISH_APPROACH:
        snapshot_.in_digit_zone = (s_cal <= 9.35);
        snapshot_.next_landmark_name = "finish";
        snapshot_.dist_to_next_landmark_m = snapshot_.dist_to_finish_m;
        snapshot_.expected_curvature_inv_m = 0.35;
        snapshot_.recommended_speed_mps = 0.46;
        snapshot_.next_landmark_target_speed_mps = 0.30;
        snapshot_.pre_slowdown_advisory = true;
        snapshot_.pre_slowdown_target_speed_ratio = 0.75;
        break;
      case RingSegment::UNKNOWN:
      default:
        snapshot_.next_landmark_name = "none";
        snapshot_.dist_to_next_landmark_m = 0.0;
        snapshot_.expected_curvature_inv_m = 0.30;
        snapshot_.recommended_speed_mps = 0.60;
        break;
    }

    if (s_cal >= config_.finish_nominal_lap_dist_m - 1.50) {
      const double prog = std::clamp(
        (s_cal - (config_.finish_nominal_lap_dist_m - 1.50)) / 1.50, 0.0, 1.0);
      const double y_bonus = (yellow_seen_count_ >= 3) ? 0.15 : 0.0;
      snapshot_.finish_zone_likelihood = std::clamp(0.85 * prog + y_bonus, 0.0, 1.0);
    }

    if (in.line_lost && snapshot_.lost_line_recovery_hint_dir == 0 &&
        std::abs(snapshot_.window_net_dyaw_deg) >= 12.0)
    {
      snapshot_.lost_line_recovery_hint_dir =
        (snapshot_.window_net_dyaw_deg > 0.0) ? 1 : -1;
    }
  }
};

}  // namespace line_follower

#endif  // LINE_FOLLOWER_RING_MAP_MEMORY_HPP_
