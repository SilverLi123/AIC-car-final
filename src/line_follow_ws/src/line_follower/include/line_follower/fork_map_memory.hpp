#ifndef LINE_FOLLOWER_FORK_MAP_MEMORY_HPP_
#define LINE_FOLLOWER_FORK_MAP_MEMORY_HPP_

#include <algorithm>
#include <cmath>
#include <deque>

#include "line_follower/track_map_memory.hpp"

namespace line_follower {

enum class ForkSegment : int {
  UNKNOWN = 0,
  START_CORRIDOR = 1,
  FORK1_BRANCH = 2,
  TRANSIT_TO_FORK2 = 3,
  FORK2_DECISION = 4,
  INNER_APPROACH_T = 5,
  T_MERGE_EXEC = 6,
  OUTER_PENINSULA = 7,
  POST_MERGE_LOOP = 8,
  FINISH_APPROACH = 9,
};

enum class ForkBranch : int {
  UNKNOWN = 0,
  INNER_SHORTCUT = 1,
  OUTER_PENINSULA = 2,
};

inline const char * segment_name(ForkSegment seg)
{
  switch (seg) {
    case ForkSegment::START_CORRIDOR:   return "START_CORRIDOR";
    case ForkSegment::FORK1_BRANCH:     return "FORK1_BRANCH";
    case ForkSegment::TRANSIT_TO_FORK2: return "TRANSIT_TO_FORK2";
    case ForkSegment::FORK2_DECISION:   return "FORK2_DECISION";
    case ForkSegment::INNER_APPROACH_T: return "INNER_APPROACH_T";
    case ForkSegment::T_MERGE_EXEC:     return "T_MERGE_EXEC";
    case ForkSegment::OUTER_PENINSULA:  return "OUTER_PENINSULA";
    case ForkSegment::POST_MERGE_LOOP:  return "POST_MERGE_LOOP";
    case ForkSegment::FINISH_APPROACH:  return "FINISH_APPROACH";
    case ForkSegment::UNKNOWN:
    default:                            return "UNKNOWN";
  }
}

inline const char * branch_name(ForkBranch branch)
{
  switch (branch) {
    case ForkBranch::INNER_SHORTCUT:  return "INNER_SHORTCUT";
    case ForkBranch::OUTER_PENINSULA: return "OUTER_PENINSULA";
    case ForkBranch::UNKNOWN:
    default:                          return "UNKNOWN";
  }
}

struct ForkMapConfig {
  // Real-track landmark intervals grounded in 25 fork_* ROS bags:
  //   Fork 1: ~1.82-1.94m, Yellow #2: ~2.53-2.60m, Fork 2: ~2.89-3.07m,
  //   Inner T-wall: ~4.21-4.30m, Inner exit: ~4.61m, Inner finish: ~9.0-9.4m,
  //   Outer Yellow #3: ~8.34m, Outer finish: ~10.6-10.8m.
  double fork1_min_lap_dist_m{1.45};
  double fork1_max_lap_dist_m{2.25};
  double fork2_min_lap_dist_m{2.25};
  double fork2_decision_max_start_lap_dist_m{3.40};
  double fork2_decision_max_end_lap_dist_m{4.05};

  // Rolling/candidate decision window thresholds for INNER_SHORTCUT vs OUTER_PENINSULA.
  double inner_window_min_dist_m{0.45};
  double inner_window_max_dist_m{0.90};
  double inner_net_dyaw_threshold_deg{-45.0};
  double inner_monotonicity_min{0.80};
  double inner_avoid_override_net_dyaw_deg{-50.0};
  double inner_max_avoid_ratio{0.70};

  double outer_confirm_window_dist_m{0.85};
  double outer_confirm_net_dyaw_min_deg{-35.0};

  // Downstream landmarks & advisory leads.
  double inner_t_wall_nominal_lap_dist_m{4.25};
  double inner_post_merge_lap_dist_m{4.65};
  double inner_yellow3_nominal_lap_dist_m{6.85};
  double inner_finish_lap_dist_m{9.10};

  double outer_post_loop_lap_dist_m{6.80};
  double outer_yellow3_nominal_lap_dist_m{8.34};
  double outer_finish_lap_dist_m{10.65};

  double finish_approach_lead_m{0.90};
  double pre_slowdown_lead_m{0.45};
  double yellow_soft_anchor1_m{0.83};
  double yellow_soft_anchor2_m{2.56};
  double yellow_soft_calibration_max_shift_m{0.25};

  double ring_buffer_span_m{1.30};
};

struct ForkMapInput {
  double total_dist_m{0.0};
  double unwrapped_yaw_rad{0.0};
  double linear_speed_mps{0.0};
  double angular_z_rps{0.0};
  bool det_right_active{false};
  bool red_avoid_active{false};
  bool line_lost{false};
  bool t_merge_triggered{false};
  bool t_merge_completed{false};
};

struct ForkMapSnapshot {
  ForkSegment segment{ForkSegment::UNKNOWN};
  ForkBranch branch{ForkBranch::UNKNOWN};
  int lap_index{1};
  int yellow_seen_count{0};
  int passed_segments_mask{0};

  double lap_dist_m{0.0};
  double calibrated_lap_dist_m{0.0};
  double lap_yaw_deg{0.0};

  double window_dist_m{0.0};
  double window_net_dyaw_deg{0.0};
  double window_monotonicity{0.0};
  double window_curvature_inv_m{0.0};
  double window_avoid_ratio{0.0};

  double dist_to_next_landmark_m{0.0};
  const char * next_landmark_name{"fork1"};

  bool arm_tmerge{false};
  bool pre_slowdown_advisory{false};
  double pre_slowdown_target_speed_ratio{1.0};
  double finish_zone_likelihood{0.0};
  int lost_line_recovery_hint_dir{0};  // -1 right, +1 left, 0 neutral
  int red_avoid_curve_bias_dir{0};     // -1 right, +1 left, 0 neutral
};

class ForkMapMemory {
public:
  explicit ForkMapMemory(const ForkMapConfig & config = ForkMapConfig{})
  : config_(config)
  {
    reset_lap(0.0, 0.0, false);
  }

  void set_config(const ForkMapConfig & config) { config_ = config; }
  const ForkMapConfig & config() const { return config_; }

  void reset_lap(double total_dist_m, double unwrapped_yaw_rad, bool increment_lap = true)
  {
    if (increment_lap && initialized_) {
      lap_index_ += 1;
    } else if (!initialized_) {
      lap_index_ = 1;
    }
    initialized_ = true;
    lap_start_dist_m_ = total_dist_m;
    lap_start_yaw_rad_ = unwrapped_yaw_rad;
    last_sample_dist_m_ = total_dist_m;
    last_sample_yaw_rad_ = unwrapped_yaw_rad;
    yellow_cal_offset_m_ = 0.0;
    yellow_seen_count_ = 0;
    yellow3_seen_ = false;
    yellow3_seen_lap_dist_m_ = 0.0;
    passed_segments_mask_ = 0;

    segment_ = ForkSegment::START_CORRIDOR;
    branch_ = ForkBranch::UNKNOWN;
    t_merge_triggered_ = false;
    t_merge_completed_ = false;

    det_window_active_ = false;
    det_window_start_lap_dist_m_ = 0.0;
    det_window_start_yaw_rad_ = 0.0;

    fork1_passed_ = false;
    history_.clear();

    snapshot_ = ForkMapSnapshot{};
    snapshot_.lap_index = lap_index_;
    snapshot_.segment = segment_;
    snapshot_.branch = branch_;
    mark_segment(segment_);
  }

  // Auxiliary soft calibration only: ignores wild/unexpected yellow detections so
  // missing or spurious yellow lines can never prevent Fork 2 / T-merge classification.
  void on_yellow_line(int /*total_yellow_count*/, double total_dist_m)
  {
    if (!initialized_) {
      reset_lap(total_dist_m, 0.0, false);
    }
    yellow_seen_count_ += 1;
    const double raw_lap_dist = std::max(0.0, total_dist_m - lap_start_dist_m_);

    auto apply_bounded_cal = [&](double expected_m, double low_m, double high_m) {
      if (raw_lap_dist >= low_m && raw_lap_dist <= high_m) {
        const double err = expected_m - raw_lap_dist;
        yellow_cal_offset_m_ = std::clamp(
          err, -config_.yellow_soft_calibration_max_shift_m, config_.yellow_soft_calibration_max_shift_m);
        return true;
      }
      return false;
    };

    if (raw_lap_dist >= 0.45 && raw_lap_dist <= 1.35) {
      apply_bounded_cal(config_.yellow_soft_anchor1_m, 0.45, 1.35);
    } else if (raw_lap_dist >= 2.05 && raw_lap_dist <= 2.95) {
      apply_bounded_cal(config_.yellow_soft_anchor2_m, 2.05, 2.95);
    } else if (raw_lap_dist >= 5.80) {
      yellow3_seen_ = true;
      yellow3_seen_lap_dist_m_ = std::max(0.0, raw_lap_dist + yellow_cal_offset_m_);
      if (branch_ == ForkBranch::INNER_SHORTCUT) {
        apply_bounded_cal(config_.inner_yellow3_nominal_lap_dist_m, 5.80, 8.00);
      } else if (branch_ == ForkBranch::OUTER_PENINSULA) {
        apply_bounded_cal(config_.outer_yellow3_nominal_lap_dist_m, 7.20, 9.60);
      }
    }
  }

  const ForkMapSnapshot & update(const ForkMapInput & in)
  {
    if (!initialized_) {
      reset_lap(in.total_dist_m, in.unwrapped_yaw_rad, false);
    }

    const double raw_lap_dist = std::max(0.0, in.total_dist_m - lap_start_dist_m_);
    const double s_lap = std::max(0.0, raw_lap_dist + yellow_cal_offset_m_);
    const double lap_yaw_deg = (in.unwrapped_yaw_rad - lap_start_yaw_rad_) * kRadToDeg;

    if (in.t_merge_triggered) {
      t_merge_triggered_ = true;
    }
    if (in.t_merge_completed) {
      t_merge_completed_ = true;
    }

    append_sample(s_lap, in.unwrapped_yaw_rad, in.linear_speed_mps, in.angular_z_rps, in.red_avoid_active);

    // 1) Track Fork 1 vs Fork 2 candidate windows triggered by detection_cmd.
    if (in.det_right_active && branch_ == ForkBranch::UNKNOWN) {
      if (s_lap >= config_.fork1_min_lap_dist_m && s_lap < config_.fork1_max_lap_dist_m) {
        if (segment_ == ForkSegment::START_CORRIDOR) {
          segment_ = ForkSegment::FORK1_BRANCH;
          mark_segment(segment_);
        }
      } else if (
        s_lap >= config_.fork2_min_lap_dist_m &&
        s_lap <= config_.fork2_decision_max_start_lap_dist_m &&
        !det_window_active_)
      {
        det_window_active_ = true;
        det_window_start_lap_dist_m_ = s_lap;
        det_window_start_yaw_rad_ = in.unwrapped_yaw_rad;
        if (segment_ < ForkSegment::FORK2_DECISION) {
          segment_ = ForkSegment::FORK2_DECISION;
          mark_segment(segment_);
        }
      }
    }

    if (s_lap >= config_.fork1_max_lap_dist_m && !fork1_passed_) {
      fork1_passed_ = true;
      if (branch_ == ForkBranch::UNKNOWN && segment_ < ForkSegment::TRANSIT_TO_FORK2) {
        segment_ = ForkSegment::TRANSIT_TO_FORK2;
        mark_segment(segment_);
      }
    }

    // 2) Evaluate branch motion signatures (independent of yellow_count; det_right optional!).
    WindowStats active_stats{};
    if (branch_ == ForkBranch::UNKNOWN && !t_merge_completed_) {
      WindowStats best_inner_candidate{};
      const bool found_rolling_inner = find_best_inner_window(&best_inner_candidate);

      if (det_window_active_) {
        active_stats = compute_window_since(det_window_start_lap_dist_m_);
        if (is_inner_signature(det_window_start_lap_dist_m_, s_lap, active_stats)) {
          branch_ = ForkBranch::INNER_SHORTCUT;
        } else if (
          s_lap >= (config_.fork2_decision_max_end_lap_dist_m - 0.20) &&
          active_stats.dist_m >= config_.outer_confirm_window_dist_m &&
          active_stats.net_dyaw_deg > config_.outer_confirm_net_dyaw_min_deg)
        {
          branch_ = ForkBranch::OUTER_PENINSULA;
          det_window_active_ = false;
        }
      }

      if (branch_ == ForkBranch::UNKNOWN && found_rolling_inner) {
        branch_ = ForkBranch::INNER_SHORTCUT;
        active_stats = best_inner_candidate;
        det_window_active_ = false;
      }

      if (branch_ == ForkBranch::UNKNOWN && s_lap > config_.fork2_decision_max_end_lap_dist_m) {
        branch_ = ForkBranch::OUTER_PENINSULA;
        det_window_active_ = false;
      }
    } else if (history_.size() >= 2U) {
      active_stats = compute_rolling_window(std::min(0.70, s_lap));
    }

    // 3) Advance semantic segment progression cleanly.
    if (t_merge_completed_ ||
        (branch_ == ForkBranch::INNER_SHORTCUT && s_lap >= config_.inner_post_merge_lap_dist_m))
    {
      if (s_lap >= config_.inner_finish_lap_dist_m - config_.finish_approach_lead_m) {
        segment_ = ForkSegment::FINISH_APPROACH;
      } else {
        segment_ = ForkSegment::POST_MERGE_LOOP;
      }
    } else if (t_merge_triggered_) {
      segment_ = ForkSegment::T_MERGE_EXEC;
    } else if (branch_ == ForkBranch::INNER_SHORTCUT) {
      segment_ = ForkSegment::INNER_APPROACH_T;
    } else if (branch_ == ForkBranch::OUTER_PENINSULA) {
      if (s_lap >= config_.outer_finish_lap_dist_m - config_.finish_approach_lead_m) {
        segment_ = ForkSegment::FINISH_APPROACH;
      } else if (s_lap >= config_.outer_post_loop_lap_dist_m) {
        segment_ = ForkSegment::POST_MERGE_LOOP;
      } else {
        segment_ = ForkSegment::OUTER_PENINSULA;
      }
    } else if (s_lap >= config_.fork2_min_lap_dist_m && segment_ < ForkSegment::FORK2_DECISION) {
      segment_ = ForkSegment::FORK2_DECISION;
    }
    mark_segment(segment_);

    // 4) Populate snapshot decisions and shadow advisories.
    snapshot_.segment = segment_;
    snapshot_.branch = branch_;
    snapshot_.lap_index = lap_index_;
    snapshot_.yellow_seen_count = yellow_seen_count_;
    snapshot_.passed_segments_mask = passed_segments_mask_;
    snapshot_.lap_dist_m = raw_lap_dist;
    snapshot_.calibrated_lap_dist_m = s_lap;
    snapshot_.lap_yaw_deg = lap_yaw_deg;

    snapshot_.window_dist_m = active_stats.dist_m;
    snapshot_.window_net_dyaw_deg = active_stats.net_dyaw_deg;
    snapshot_.window_monotonicity = active_stats.monotonicity;
    snapshot_.window_curvature_inv_m = active_stats.mean_curvature_inv_m;
    snapshot_.window_avoid_ratio = active_stats.avoid_ratio;

    snapshot_.arm_tmerge =
      (branch_ == ForkBranch::INNER_SHORTCUT) && !t_merge_completed_ &&
      (s_lap <= config_.inner_post_merge_lap_dist_m + 0.35);

    update_advisories(s_lap, in);
    return snapshot_;
  }

  const ForkMapSnapshot & snapshot() const { return snapshot_; }

private:
  struct Sample {
    double lap_dist_m;
    double yaw_rad;
    double abs_dyaw_cum_rad;
    double speed_mps;
    double curvature_inv_m;
    bool red_avoid_active;
  };

  struct WindowStats {
    double dist_m{0.0};
    double net_dyaw_deg{0.0};
    double monotonicity{0.0};
    double mean_curvature_inv_m{0.0};
    double avoid_ratio{0.0};
  };

  static constexpr double kRadToDeg = 57.29577951308232;

  ForkMapConfig config_{};
  bool initialized_{false};
  int lap_index_{1};
  double lap_start_dist_m_{0.0};
  double lap_start_yaw_rad_{0.0};
  double last_sample_dist_m_{0.0};
  double last_sample_yaw_rad_{0.0};

  double yellow_cal_offset_m_{0.0};
  int yellow_seen_count_{0};
  bool yellow3_seen_{false};
  double yellow3_seen_lap_dist_m_{0.0};
  int passed_segments_mask_{0};

  ForkSegment segment_{ForkSegment::UNKNOWN};
  ForkBranch branch_{ForkBranch::UNKNOWN};
  bool fork1_passed_{false};
  bool t_merge_triggered_{false};
  bool t_merge_completed_{false};

  bool det_window_active_{false};
  double det_window_start_lap_dist_m_{0.0};
  double det_window_start_yaw_rad_{0.0};

  std::deque<Sample> history_;
  ForkMapSnapshot snapshot_{};

  void mark_segment(ForkSegment seg)
  {
    const int bit = static_cast<int>(seg);
    if (bit > 0 && bit < 30) {
      passed_segments_mask_ |= (1 << bit);
    }
  }

  void append_sample(
    double lap_dist_m, double yaw_rad, double speed_mps, double angular_z_rps, bool red_avoid_active)
  {
    const double dyaw = yaw_rad - last_sample_yaw_rad_;
    const double prev_abs = history_.empty() ? 0.0 : history_.back().abs_dyaw_cum_rad;
    const double curv = std::abs(angular_z_rps) / std::max(std::abs(speed_mps), 0.10);

    // Avoid duplicating stationary ticks once history is non-empty.
    if (history_.empty() || (lap_dist_m - history_.back().lap_dist_m) >= 0.005 || std::abs(dyaw) >= 0.004) {
      history_.push_back(Sample{
        lap_dist_m,
        yaw_rad,
        prev_abs + std::abs(dyaw),
        speed_mps,
        curv,
        red_avoid_active,
      });
    } else if (!history_.empty()) {
      history_.back().abs_dyaw_cum_rad += std::abs(dyaw);
      history_.back().yaw_rad = yaw_rad;
      history_.back().red_avoid_active = history_.back().red_avoid_active || red_avoid_active;
    }

    last_sample_dist_m_ = lap_dist_m;
    last_sample_yaw_rad_ = yaw_rad;

    while (history_.size() > 2U && (lap_dist_m - history_.front().lap_dist_m) > config_.ring_buffer_span_m) {
      history_.pop_front();
    }
  }

  WindowStats stats_between(std::size_t idx_start, std::size_t idx_end) const
  {
    WindowStats st{};
    if (idx_end <= idx_start || idx_end >= history_.size()) {
      return st;
    }
    const auto & a = history_[idx_start];
    const auto & b = history_[idx_end];
    st.dist_m = std::max(0.0, b.lap_dist_m - a.lap_dist_m);
    const double net_rad = b.yaw_rad - a.yaw_rad;
    const double abs_rad = std::max(0.0, b.abs_dyaw_cum_rad - a.abs_dyaw_cum_rad);
    st.net_dyaw_deg = net_rad * kRadToDeg;
    st.monotonicity = (abs_rad > 1e-4) ? std::min(1.0, std::abs(net_rad) / abs_rad) : 0.0;

    std::size_t count = 0U;
    std::size_t avoid_cnt = 0U;
    double curv_sum = 0.0;
    for (std::size_t k = idx_start + 1U; k <= idx_end; ++k) {
      curv_sum += history_[k].curvature_inv_m;
      if (history_[k].red_avoid_active) {
        avoid_cnt += 1U;
      }
      count += 1U;
    }
    if (count > 0U) {
      st.mean_curvature_inv_m = curv_sum / static_cast<double>(count);
      st.avoid_ratio = static_cast<double>(avoid_cnt) / static_cast<double>(count);
    }
    return st;
  }

  WindowStats compute_window_since(double start_lap_dist_m) const
  {
    if (history_.size() < 2U) {
      return WindowStats{};
    }
    std::size_t idx_start = 0U;
    for (std::size_t i = 0U; i < history_.size(); ++i) {
      if (history_[i].lap_dist_m >= start_lap_dist_m) {
        idx_start = i;
        break;
      }
    }
    return stats_between(idx_start, history_.size() - 1U);
  }

  WindowStats compute_rolling_window(double span_m) const
  {
    if (history_.size() < 2U) {
      return WindowStats{};
    }
    const double target_start = history_.back().lap_dist_m - span_m;
    return compute_window_since(target_start);
  }

  bool is_inner_signature(double start_lap_dist_m, double end_lap_dist_m, const WindowStats & st) const
  {
    if (start_lap_dist_m < config_.fork2_min_lap_dist_m ||
        start_lap_dist_m > config_.fork2_decision_max_start_lap_dist_m ||
        end_lap_dist_m > config_.fork2_decision_max_end_lap_dist_m)
    {
      return false;
    }
    if (st.dist_m < config_.inner_window_min_dist_m || st.dist_m > config_.inner_window_max_dist_m + 0.25) {
      return false;
    }
    if (st.net_dyaw_deg > config_.inner_net_dyaw_threshold_deg) {
      return false;
    }
    if (st.monotonicity < config_.inner_monotonicity_min) {
      return false;
    }
    if (st.avoid_ratio > config_.inner_max_avoid_ratio &&
        st.net_dyaw_deg > config_.inner_avoid_override_net_dyaw_deg)
    {
      return false;
    }
    return true;
  }

  bool find_best_inner_window(WindowStats * out_stats) const
  {
    if (history_.size() < 3U) {
      return false;
    }
    const std::size_t end_idx = history_.size() - 1U;
    const double end_s = history_[end_idx].lap_dist_m;
    if (end_s < config_.fork2_min_lap_dist_m || end_s > config_.fork2_decision_max_end_lap_dist_m) {
      return false;
    }

    bool matched = false;
    WindowStats best{};
    for (std::size_t i = 0U; i < end_idx; ++i) {
      const double start_s = history_[i].lap_dist_m;
      const double span = end_s - start_s;
      if (span < config_.inner_window_min_dist_m || span > config_.inner_window_max_dist_m) {
        continue;
      }
      const WindowStats st = stats_between(i, end_idx);
      if (is_inner_signature(start_s, end_s, st)) {
        if (!matched || st.net_dyaw_deg < best.net_dyaw_deg) {
          matched = true;
          best = st;
        }
      }
    }
    if (matched && out_stats != nullptr) {
      *out_stats = best;
    }
    return matched;
  }

  void update_advisories(double s_lap, const ForkMapInput & in)
  {
    snapshot_.pre_slowdown_advisory = false;
    snapshot_.pre_slowdown_target_speed_ratio = 1.0;
    snapshot_.lost_line_recovery_hint_dir = 0;
    snapshot_.red_avoid_curve_bias_dir = 0;
    snapshot_.finish_zone_likelihood = 0.0;

    // Next expected landmark & pre-slowdown advisory.
    if (s_lap < 2.05) {
      snapshot_.next_landmark_name = "fork1";
      snapshot_.dist_to_next_landmark_m = std::max(0.0, 1.88 - s_lap);
    } else if (branch_ == ForkBranch::UNKNOWN) {
      snapshot_.next_landmark_name = "fork2";
      snapshot_.dist_to_next_landmark_m = std::max(0.0, 2.98 - s_lap);
      if (snapshot_.dist_to_next_landmark_m <= config_.pre_slowdown_lead_m) {
        snapshot_.pre_slowdown_advisory = true;
        snapshot_.pre_slowdown_target_speed_ratio = 0.88;
      }
    } else if (branch_ == ForkBranch::INNER_SHORTCUT && !t_merge_completed_) {
      snapshot_.next_landmark_name = "t_wall";
      snapshot_.dist_to_next_landmark_m = std::max(0.0, config_.inner_t_wall_nominal_lap_dist_m - s_lap);
      if (snapshot_.dist_to_next_landmark_m <= config_.pre_slowdown_lead_m + 0.10) {
        snapshot_.pre_slowdown_advisory = true;
        snapshot_.pre_slowdown_target_speed_ratio = 0.78;
      }
    } else {
      const double finish_m =
        (branch_ == ForkBranch::OUTER_PENINSULA) ? config_.outer_finish_lap_dist_m : config_.inner_finish_lap_dist_m;
      const double y3_m =
        (branch_ == ForkBranch::OUTER_PENINSULA) ? config_.outer_yellow3_nominal_lap_dist_m : config_.inner_yellow3_nominal_lap_dist_m;
      if (!yellow3_seen_ && s_lap < y3_m) {
        snapshot_.next_landmark_name = "yellow3";
        snapshot_.dist_to_next_landmark_m = std::max(0.0, y3_m - s_lap);
      } else {
        snapshot_.next_landmark_name = "finish";
        snapshot_.dist_to_next_landmark_m = std::max(0.0, finish_m - s_lap);
        if (snapshot_.dist_to_next_landmark_m <= config_.finish_approach_lead_m) {
          snapshot_.pre_slowdown_advisory = true;
          snapshot_.pre_slowdown_target_speed_ratio = 0.85;
        }
      }

      if (s_lap >= finish_m - 1.60) {
        const double prog = std::clamp((s_lap - (finish_m - 1.60)) / 1.60, 0.0, 1.0);
        const double y3_bonus = yellow3_seen_ ? 0.20 : 0.0;
        snapshot_.finish_zone_likelihood = std::clamp(0.75 * prog + y3_bonus, 0.0, 1.0);
      } else if (yellow3_seen_) {
        snapshot_.finish_zone_likelihood = 0.35;
      }
    }

    // Curve bias & lost-line recovery hint based on current segment geometry.
    if (segment_ == ForkSegment::INNER_APPROACH_T) {
      snapshot_.red_avoid_curve_bias_dir = -1;  // Curve swings right; avoid swinging further inside unless needed
      if (in.line_lost) {
        snapshot_.lost_line_recovery_hint_dir = -1;  // Bias right search if lost mid-inner-turn
      }
    } else if (segment_ == ForkSegment::T_MERGE_EXEC) {
      snapshot_.red_avoid_curve_bias_dir = 1;  // T-merge turns left
      if (in.line_lost) {
        snapshot_.lost_line_recovery_hint_dir = 1;
      }
    } else if (segment_ == ForkSegment::OUTER_PENINSULA || segment_ == ForkSegment::POST_MERGE_LOOP) {
      if (in.line_lost && snapshot_.window_net_dyaw_deg <= -20.0) {
        snapshot_.lost_line_recovery_hint_dir = -1;
      }
    }
  }
};

inline TrackMapSnapshot to_track_snapshot(
  const ForkMapSnapshot & s,
  const ForkMapConfig & cfg = ForkMapConfig{})
{
  TrackMapSnapshot out;
  out.map_type = TrackMapType::FORK;
  out.segment_name = segment_name(s.segment);
  out.branch_name = branch_name(s.branch);
  out.lap_index = s.lap_index;
  out.yellow_seen_count = s.yellow_seen_count;

  out.lap_dist_m = s.lap_dist_m;
  out.calibrated_lap_dist_m = s.calibrated_lap_dist_m;
  out.lap_yaw_deg = s.lap_yaw_deg;

  out.window_dist_m = s.window_dist_m;
  out.window_net_dyaw_deg = s.window_net_dyaw_deg;
  out.window_monotonicity = s.window_monotonicity;
  out.window_curvature_inv_m = s.window_curvature_inv_m;
  out.window_avoid_ratio = s.window_avoid_ratio;

  out.dist_to_next_landmark_m = s.dist_to_next_landmark_m;
  out.next_landmark_name = s.next_landmark_name;

  const double finish_m =
    (s.branch == ForkBranch::OUTER_PENINSULA) ?
    cfg.outer_finish_lap_dist_m :
    cfg.inner_finish_lap_dist_m;
  out.dist_to_finish_m = std::max(0.0, finish_m - s.calibrated_lap_dist_m);

  out.pre_slowdown_advisory = s.pre_slowdown_advisory;
  out.pre_slowdown_target_speed_ratio = s.pre_slowdown_target_speed_ratio;
  out.finish_zone_likelihood = s.finish_zone_likelihood;
  out.arm_tmerge = s.arm_tmerge;
  out.lost_line_recovery_hint_dir = s.lost_line_recovery_hint_dir;
  out.red_avoid_curve_bias_dir = s.red_avoid_curve_bias_dir;

  switch (s.segment) {
    case ForkSegment::START_CORRIDOR:
      out.expected_curvature_inv_m = 0.05;
      out.recommended_speed_mps = 0.72;
      out.next_landmark_target_speed_mps = 0.50;
      break;
    case ForkSegment::FORK1_BRANCH:
      out.in_digit_zone = true;
      out.expected_curvature_inv_m = 0.75;
      out.recommended_speed_mps = 0.56;
      out.next_landmark_target_speed_mps = 0.48;
      break;
    case ForkSegment::TRANSIT_TO_FORK2:
      out.expected_curvature_inv_m = 0.25;
      out.recommended_speed_mps = 0.66;
      out.next_landmark_target_speed_mps = 0.48;
      break;
    case ForkSegment::FORK2_DECISION:
      out.in_digit_zone = true;
      out.expected_curvature_inv_m = 0.90;
      out.recommended_speed_mps = 0.54;
      out.next_landmark_target_speed_mps = 0.42;
      break;
    case ForkSegment::INNER_APPROACH_T:
      out.expected_curvature_inv_m = 0.60;
      out.recommended_speed_mps = 0.50;
      out.next_landmark_target_speed_mps = 0.34;
      if (out.lost_line_recovery_hint_dir == 0) {
        out.lost_line_recovery_hint_dir = -1;
      }
      break;
    case ForkSegment::T_MERGE_EXEC:
      out.expected_curvature_inv_m = 2.20;
      out.recommended_speed_mps = 0.34;
      out.next_landmark_target_speed_mps = 0.34;
      if (out.lost_line_recovery_hint_dir == 0) {
        out.lost_line_recovery_hint_dir = 1;
      }
      break;
    case ForkSegment::OUTER_PENINSULA:
      out.expected_curvature_inv_m = 1.45;
      out.recommended_speed_mps = 0.56;
      out.next_landmark_target_speed_mps = 0.45;
      if (out.lost_line_recovery_hint_dir == 0 && s.window_net_dyaw_deg <= -15.0) {
        out.lost_line_recovery_hint_dir = -1;
      }
      break;
    case ForkSegment::POST_MERGE_LOOP:
      out.expected_curvature_inv_m = 1.10;
      out.recommended_speed_mps = 0.58;
      out.next_landmark_target_speed_mps = 0.40;
      break;
    case ForkSegment::FINISH_APPROACH:
      out.expected_curvature_inv_m = 2.35;
      out.recommended_speed_mps = 0.42;
      out.next_landmark_target_speed_mps = 0.28;
      if (out.lost_line_recovery_hint_dir == 0 && std::abs(s.window_net_dyaw_deg) >= 12.0) {
        out.lost_line_recovery_hint_dir = (s.window_net_dyaw_deg >= 0.0) ? 1 : -1;
      }
      break;
    case ForkSegment::UNKNOWN:
    default:
      out.expected_curvature_inv_m = 0.30;
      out.recommended_speed_mps = 0.60;
      out.next_landmark_target_speed_mps = 0.50;
      break;
  }
  return out;
}

}  // namespace line_follower

#endif  // LINE_FOLLOWER_FORK_MAP_MEMORY_HPP_
