#ifndef LINE_FOLLOWER_LINE_LOST_RECOVERY_HPP_
#define LINE_FOLLOWER_LINE_LOST_RECOVERY_HPP_

#include <algorithm>
#include <array>
#include <cmath>

namespace line_follower {

enum class LineLostPhase : int {
  TRACKING = 0,
  COAST_TRAJ = 1,
  ACTIVE_SEARCH = 2,
  REJOIN_BLEND = 3,
  SAFETY_ABORT = 4,
};

inline const char * line_lost_phase_name(LineLostPhase p)
{
  switch (p) {
    case LineLostPhase::TRACKING:      return "TRACKING";
    case LineLostPhase::COAST_TRAJ:    return "COAST_TRAJ";
    case LineLostPhase::ACTIVE_SEARCH: return "ACTIVE_SEARCH";
    case LineLostPhase::REJOIN_BLEND:  return "REJOIN_BLEND";
    case LineLostPhase::SAFETY_ABORT:  return "SAFETY_ABORT";
    default:                           return "UNKNOWN";
  }
}

struct LineLostConfig {
  double coast_speed_mps{0.22};
  double search_speed_mps{0.18};
  double coast_duration_sec{0.55};
  double search_yaw_rate_rps{0.85};
  double max_yaw_rate_rps{1.20};
  double max_lost_dist_m{0.70};
  double max_lost_yaw_deg{75.0};
  double max_lost_time_sec{2.20};
  int rejoin_confirm_frames{2};
  double rejoin_blend_sec{0.18};
  double history_window_sec{0.60};
  double ntp_jump_reject_m{0.50};
};

struct LineLostValidSample {
  bool valid{false};
  double now_sec{0.0};
  double near_error{0.0};
  double far_error{0.0};
  double yaw_cmd_rps{0.0};
  double speed_mps{0.0};
  double odom_dist_m{0.0};
  double odom_yaw_rad{0.0};
  bool odom_valid{false};
};

struct LineLostStepInput {
  double now_sec{0.0};
  bool line_detected{false};
  double near_error{0.0};
  double far_error{0.0};
  double nominal_speed_mps{0.0};
  double nominal_yaw_rps{0.0};
  bool odom_valid{false};
  double odom_total_dist_m{0.0};
  double odom_yaw_rad{0.0};
  int map_hint_dir{0};   // +1 left, -1 right, 0 neutral
  bool map_hint_valid{false};
  bool yield_to_finish_stop{false};
};

struct LineLostDecision {
  LineLostPhase phase{LineLostPhase::TRACKING};
  bool override_control{false};
  bool publish_stop{false};
  double speed{0.0};
  double yaw{0.0};
  double lost_dist_m{0.0};
  double lost_yaw_deg{0.0};
  double lost_time_sec{0.0};
  int chosen_dir{0};
  const char * reason{"tracking"};
};

class LineLostRecovery {
public:
  LineLostRecovery() { reset(); }

  void set_config(const LineLostConfig & cfg) { cfg_ = cfg; }
  const LineLostConfig & config() const { return cfg_; }
  LineLostPhase phase() const { return phase_; }

  void reset()
  {
    phase_ = LineLostPhase::TRACKING;
    for (auto & s : history_) {
      s = LineLostValidSample{};
    }
    hist_head_ = 0U;
    lost_start_sec_ = 0.0;
    last_step_sec_ = 0.0;
    lost_dist_accum_ = 0.0;
    lost_odom_init_ = false;
    lost_odom_prev_dist_ = 0.0;
    lost_yaw_init_ = false;
    lost_start_yaw_rad_ = 0.0;
    coast_yaw_ = 0.0;
    chosen_dir_ = 0;
    last_recovery_speed_ = 0.0;
    last_recovery_yaw_ = 0.0;
    confirm_count_ = 0;
    rejoin_start_sec_ = 0.0;
    rejoin_start_speed_ = 0.0;
    rejoin_start_yaw_ = 0.0;
  }

  LineLostDecision step(const LineLostStepInput & in)
  {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kRad2Deg = 57.2957795130823208768;

    LineLostDecision out;
    if (phase_ == LineLostPhase::SAFETY_ABORT) {
      out.phase = LineLostPhase::SAFETY_ABORT;
      out.override_control = true;
      out.publish_stop = true;
      out.speed = 0.0;
      out.yaw = 0.0;
      out.lost_dist_m = lost_dist_accum_;
      out.lost_time_sec = std::max(0.0, in.now_sec - lost_start_sec_);
      out.chosen_dir = chosen_dir_;
      out.reason = "safety_abort_latched";
      return out;
    }

    if (in.line_detected) {
      push_valid_sample(in);

      if (phase_ == LineLostPhase::TRACKING) {
        out.phase = LineLostPhase::TRACKING;
        out.override_control = false;
        out.reason = "tracking";
        return out;
      }

      if (phase_ == LineLostPhase::COAST_TRAJ || phase_ == LineLostPhase::ACTIVE_SEARCH) {
        confirm_count_ += 1;
        const int req = std::max(1, cfg_.rejoin_confirm_frames);
        if (confirm_count_ < req) {
          out.phase = phase_;
          out.override_control = true;
          out.publish_stop = false;
          out.speed = std::min(in.nominal_speed_mps > 0.0 ? in.nominal_speed_mps : cfg_.search_speed_mps,
                               cfg_.coast_speed_mps);
          out.yaw = clamp_yaw(0.5 * last_recovery_yaw_ + 0.5 * in.nominal_yaw_rps);
          out.lost_dist_m = lost_dist_accum_;
          out.lost_time_sec = std::max(0.0, in.now_sec - lost_start_sec_);
          out.chosen_dir = chosen_dir_;
          out.reason = "reacquire_confirming";
          last_recovery_speed_ = out.speed;
          last_recovery_yaw_ = out.yaw;
          return out;
        }
        phase_ = LineLostPhase::REJOIN_BLEND;
        rejoin_start_sec_ = in.now_sec;
        rejoin_start_speed_ = last_recovery_speed_;
        rejoin_start_yaw_ = last_recovery_yaw_;
        confirm_count_ = 0;
      }

      // REJOIN_BLEND
      const double blend_dur = std::max(0.02, cfg_.rejoin_blend_sec);
      const double elapsed = std::max(0.0, in.now_sec - rejoin_start_sec_);
      const double u = std::clamp(elapsed / blend_dur, 0.0, 1.0);
      if (u >= 1.0) {
        phase_ = LineLostPhase::TRACKING;
        out.phase = LineLostPhase::TRACKING;
        out.override_control = false;
        out.reason = "rejoin_complete";
        return out;
      }
      const double w = 0.5 * (1.0 - std::cos(kPi * u));
      out.phase = LineLostPhase::REJOIN_BLEND;
      out.override_control = true;
      out.publish_stop = false;
      out.speed = rejoin_start_speed_ + w * (in.nominal_speed_mps - rejoin_start_speed_);
      out.yaw = clamp_yaw(rejoin_start_yaw_ + w * (in.nominal_yaw_rps - rejoin_start_yaw_));
      out.chosen_dir = chosen_dir_;
      out.reason = "rejoin_blend";
      return out;
    }

    // !in.line_detected
    confirm_count_ = 0;
    if (in.yield_to_finish_stop) {
      if (phase_ != LineLostPhase::TRACKING) {
        phase_ = LineLostPhase::TRACKING;
      }
      out.phase = LineLostPhase::TRACKING;
      out.override_control = false;
      out.reason = "yield_finish_stop";
      return out;
    }

    if (phase_ == LineLostPhase::TRACKING || phase_ == LineLostPhase::REJOIN_BLEND) {
      begin_lost(in);
    }

    const double dt = std::clamp(in.now_sec - last_step_sec_, 0.0, 0.20);
    last_step_sec_ = in.now_sec;
    const double lost_time = std::max(0.0, in.now_sec - lost_start_sec_);

    if (in.odom_valid) {
      if (lost_odom_init_) {
        const double ds = in.odom_total_dist_m - lost_odom_prev_dist_;
        if (ds >= 0.0 && ds <= cfg_.ntp_jump_reject_m) {
          lost_dist_accum_ += ds;
        } else {
          lost_dist_accum_ += std::max(0.0, last_recovery_speed_) * dt;
        }
      } else {
        lost_odom_init_ = true;
      }
      lost_odom_prev_dist_ = in.odom_total_dist_m;

      if (!lost_yaw_init_) {
        lost_yaw_init_ = true;
        lost_start_yaw_rad_ = in.odom_yaw_rad;
      }
    } else {
      lost_dist_accum_ += std::max(0.0, last_recovery_speed_) * dt;
    }

    const double lost_yaw_deg = lost_yaw_init_
      ? (std::abs(in.odom_yaw_rad - lost_start_yaw_rad_) * kRad2Deg)
      : 0.0;

    out.lost_dist_m = lost_dist_accum_;
    out.lost_yaw_deg = lost_yaw_deg;
    out.lost_time_sec = lost_time;
    out.chosen_dir = chosen_dir_;

    if (lost_dist_accum_ > cfg_.max_lost_dist_m) {
      phase_ = LineLostPhase::SAFETY_ABORT;
      out.phase = LineLostPhase::SAFETY_ABORT;
      out.override_control = true;
      out.publish_stop = true;
      out.speed = 0.0;
      out.yaw = 0.0;
      out.reason = "abort_max_dist";
      return out;
    }
    if (lost_yaw_deg > cfg_.max_lost_yaw_deg) {
      phase_ = LineLostPhase::SAFETY_ABORT;
      out.phase = LineLostPhase::SAFETY_ABORT;
      out.override_control = true;
      out.publish_stop = true;
      out.speed = 0.0;
      out.yaw = 0.0;
      out.reason = "abort_max_yaw";
      return out;
    }
    if (lost_time > cfg_.max_lost_time_sec) {
      phase_ = LineLostPhase::SAFETY_ABORT;
      out.phase = LineLostPhase::SAFETY_ABORT;
      out.override_control = true;
      out.publish_stop = true;
      out.speed = 0.0;
      out.yaw = 0.0;
      out.reason = "abort_max_time";
      return out;
    }

    if (lost_time <= cfg_.coast_duration_sec) {
      phase_ = LineLostPhase::COAST_TRAJ;
      out.phase = LineLostPhase::COAST_TRAJ;
      out.override_control = true;
      out.publish_stop = false;
      out.speed = cfg_.coast_speed_mps;
      out.yaw = clamp_yaw(coast_yaw_);
      out.reason = "coast_traj";
    } else {
      phase_ = LineLostPhase::ACTIVE_SEARCH;
      out.phase = LineLostPhase::ACTIVE_SEARCH;
      out.override_control = true;
      out.publish_stop = false;
      out.speed = cfg_.search_speed_mps;
      const double search_yaw = (chosen_dir_ != 0)
        ? (static_cast<double>(chosen_dir_) * cfg_.search_yaw_rate_rps)
        : (0.70 * coast_yaw_);
      out.yaw = clamp_yaw(search_yaw);
      out.reason = "active_search";
    }

    last_recovery_speed_ = out.speed;
    last_recovery_yaw_ = out.yaw;
    return out;
  }

private:
  double clamp_yaw(double y) const
  {
    const double lim = std::max(0.1, cfg_.max_yaw_rate_rps);
    return std::clamp(y, -lim, lim);
  }

  void push_valid_sample(const LineLostStepInput & in)
  {
    LineLostValidSample s;
    s.valid = true;
    s.now_sec = in.now_sec;
    s.near_error = in.near_error;
    s.far_error = in.far_error;
    s.yaw_cmd_rps = in.nominal_yaw_rps;
    s.speed_mps = in.nominal_speed_mps;
    s.odom_dist_m = in.odom_total_dist_m;
    s.odom_yaw_rad = in.odom_yaw_rad;
    s.odom_valid = in.odom_valid;
    history_[hist_head_] = s;
    hist_head_ = (hist_head_ + 1U) % history_.size();
  }

  void begin_lost(const LineLostStepInput & in)
  {
    lost_start_sec_ = in.now_sec;
    last_step_sec_ = in.now_sec;
    lost_dist_accum_ = 0.0;
    lost_odom_init_ = in.odom_valid;
    lost_odom_prev_dist_ = in.odom_total_dist_m;
    lost_yaw_init_ = in.odom_valid;
    lost_start_yaw_rad_ = in.odom_yaw_rad;

    // Fuse recent tracking trajectory within history_window_sec with map_hint_dir.
    double w_sum = 0.0;
    double yaw_sum = 0.0;
    double err_sum = 0.0;
    for (const auto & s : history_) {
      if (!s.valid) continue;
      const double age = in.now_sec - s.now_sec;
      if (age < 0.0 || age > cfg_.history_window_sec) continue;
      const double w = std::max(0.1, 1.0 - age / std::max(0.1, cfg_.history_window_sec));
      w_sum += w;
      yaw_sum += w * s.yaw_cmd_rps;
      // Positive near/far error (road to the right) corresponds to negative yaw (+1 left / -1 right).
      const double combined_err = 0.65 * s.near_error + 0.35 * s.far_error;
      err_sum += w * (-combined_err);
    }

    double hist_yaw = 0.0;
    if (w_sum > 0.0) {
      const double avg_yaw = yaw_sum / w_sum;
      const double err_dir_yaw = clamp_yaw((err_sum / w_sum) * cfg_.search_yaw_rate_rps);
      hist_yaw = 0.70 * avg_yaw + 0.30 * err_dir_yaw;
    }

    double fused_yaw = hist_yaw;
    if (in.map_hint_valid && in.map_hint_dir != 0) {
      const double hint_yaw = static_cast<double>(in.map_hint_dir) * cfg_.search_yaw_rate_rps;
      if (std::abs(hist_yaw) < 0.22) {
        fused_yaw = 0.35 * hist_yaw + 0.65 * hint_yaw;
      } else {
        fused_yaw = 0.65 * hist_yaw + 0.35 * hint_yaw;
      }
    }
    coast_yaw_ = clamp_yaw(fused_yaw);

    if (coast_yaw_ >= 0.08) {
      chosen_dir_ = 1;
    } else if (coast_yaw_ <= -0.08) {
      chosen_dir_ = -1;
    } else if (in.map_hint_valid && in.map_hint_dir != 0) {
      chosen_dir_ = in.map_hint_dir;
    } else {
      chosen_dir_ = 0;
    }

    last_recovery_speed_ = cfg_.coast_speed_mps;
    last_recovery_yaw_ = coast_yaw_;
  }

  LineLostConfig cfg_{};
  LineLostPhase phase_{LineLostPhase::TRACKING};
  std::array<LineLostValidSample, 32> history_{};
  size_t hist_head_{0U};

  double lost_start_sec_{0.0};
  double last_step_sec_{0.0};
  double lost_dist_accum_{0.0};
  bool lost_odom_init_{false};
  double lost_odom_prev_dist_{0.0};
  bool lost_yaw_init_{false};
  double lost_start_yaw_rad_{0.0};

  double coast_yaw_{0.0};
  int chosen_dir_{0};
  double last_recovery_speed_{0.0};
  double last_recovery_yaw_{0.0};
  int confirm_count_{0};
  double rejoin_start_sec_{0.0};
  double rejoin_start_speed_{0.0};
  double rejoin_start_yaw_{0.0};
};

}  // namespace line_follower

#endif  // LINE_FOLLOWER_LINE_LOST_RECOVERY_HPP_
