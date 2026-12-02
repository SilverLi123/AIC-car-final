#ifndef LINE_FOLLOWER_FINISH_STOP_CONTROLLER_HPP_
#define LINE_FOLLOWER_FINISH_STOP_CONTROLLER_HPP_

#include <algorithm>
#include <cmath>

#include "line_follower/ground_cone_avoidance.hpp"

namespace line_follower {

enum class FinishStopState : int {
  IDLE = 0,
  ARMED = 1,
  END_LOCKED = 2,
  BRAKING = 3,
  SETTLED = 4,
};

inline const char * finish_stop_state_name(FinishStopState s)
{
  switch (s) {
    case FinishStopState::ARMED:      return "ARMED";
    case FinishStopState::END_LOCKED: return "END_LOCKED";
    case FinishStopState::BRAKING:    return "BRAKING";
    case FinishStopState::SETTLED:    return "SETTLED";
    case FinishStopState::IDLE:
    default:                          return "IDLE";
  }
}

struct FinishEndObservation {
  bool valid{false};
  double bar_u{0.0};
  double bar_v{0.0};
  // Signed image tilt of the black closing bar: atan2(y_right - y_left, x_right - x_left).
  // Positive => right end of bar is lower in image => robot is angled left => turn right (negative yaw).
  double bar_angle_rad{0.0};
  double black_bar_cov{0.0};
  double end_blue_ratio{0.0};
  int white_blobs{0};
  int transitions{0};
};

struct FinishStopConfig {
  double front_overhang_m{0.155};
  double arm_finish_likelihood_min{0.40};
  int arm_min_yellow_count{3};
  int lock_confirm_frames{2};
  double min_lock_cam_x_m{0.10};
  double max_lock_cam_x_m{1.10};

  double approach_speed_cap_mps{0.34};
  double heading_align_kp{0.95};
  double heading_align_max_yaw_rps{0.45};
  double heading_align_deadband_rad{0.05};

  // Braking envelope aligned with surveyed ground calibration:
  //   d_brake = v * reaction_time + v^2 / (2 * brake_decel) + stop_margin
  double reaction_time_s{0.10};
  double brake_decel_mps2{1.60};
  double stop_margin_m{0.06};
  double reverse_brake_speed_mps{-0.52};
  double reverse_cutoff_speed_mps{0.12};
  double reverse_brake_max_sec{0.40};

  double settled_speed_eps_mps{0.035};
  double settled_yaw_eps_rps{0.10};
  double settled_hold_sec{0.25};
  double stale_odom_settle_sec{0.85};
  double ntp_jump_reject_m{0.45};
};

struct FinishStopInput {
  double now_sec{0.0};
  bool yellow_line_detected{false};
  int yellow_count{0};
  double finish_zone_likelihood{0.0};
  double dist_to_finish_hint_m{99.0};

  FinishEndObservation obs{};

  bool odom_valid{false};
  double odom_x_m{0.0};
  double odom_y_m{0.0};
  double odom_yaw_rad{0.0};
  double odom_speed_mps{0.0};
  double odom_yaw_rate_rps{0.0};

  double nominal_speed_mps{0.0};
  double nominal_yaw_rps{0.0};
};

struct FinishStopDecision {
  FinishStopState state{FinishStopState::IDLE};
  bool override_control{false};
  bool publish_stop{false};
  bool permanent_stopped{false};
  double speed{0.0};
  double yaw{0.0};
  double predicted_dist_to_end_m{-1.0};
  double brake_trigger_dist_m{0.0};
  double bar_angle_deg{0.0};
  const char * reason{"idle"};
};

class FinishStopController {
public:
  FinishStopController() = default;

  void set_config(const FinishStopConfig & cfg) { config_ = cfg; }
  const FinishStopConfig & config() const { return config_; }

  void set_homography(const GroundHomography & h) { homography_ = h; }
  const GroundHomography & homography() const { return homography_; }

  FinishStopState state() const { return state_; }
  bool is_armed_or_locked() const
  {
    return state_ == FinishStopState::ARMED || state_ == FinishStopState::END_LOCKED;
  }

  void reset()
  {
    state_ = FinishStopState::IDLE;
    confirm_hits_ = 0;
    end_lock_valid_ = false;
    end_rel_wx_ = 0.0;
    end_rel_wy_ = 0.0;
    last_bar_angle_rad_ = 0.0;
    brake_start_sec_ = -1.0;
    settled_start_sec_ = -1.0;

    prev_raw_odom_valid_ = false;
    prev_raw_x_ = 0.0;
    prev_raw_y_ = 0.0;
    prev_raw_yaw_ = 0.0;
    rel_x_m_ = 0.0;
    rel_y_m_ = 0.0;
    rel_yaw_rad_ = 0.0;
  }

  FinishStopDecision step(const FinishStopInput & in)
  {
    update_relative_odom(in);

    FinishStopDecision out;
    out.state = state_;
    out.speed = in.nominal_speed_mps;
    out.yaw = in.nominal_yaw_rps;
    out.bar_angle_deg = last_bar_angle_rad_ * 57.29577951308232;

    if (state_ == FinishStopState::SETTLED) {
      out.state = FinishStopState::SETTLED;
      out.override_control = true;
      out.publish_stop = true;
      out.permanent_stopped = true;
      out.speed = 0.0;
      out.yaw = 0.0;
      out.predicted_dist_to_end_m = compute_remaining_dist(in.obs.valid);
      out.reason = "settled_permanent_stop";
      return out;
    }

    if (state_ == FinishStopState::BRAKING) {
      if (brake_start_sec_ < 0.0) {
        brake_start_sec_ = in.now_sec;
      }
      const double brake_elapsed = std::max(0.0, in.now_sec - brake_start_sec_);
      const double v_now = in.odom_valid ? in.odom_speed_mps : 0.0;
      const double w_now = in.odom_valid ? std::abs(in.odom_yaw_rate_rps) : 0.0;

      const bool still_moving_fast =
        in.odom_valid &&
        v_now > config_.reverse_cutoff_speed_mps &&
        brake_elapsed < config_.reverse_brake_max_sec;
      if (still_moving_fast) {
        settled_start_sec_ = -1.0;
        out.state = FinishStopState::BRAKING;
        out.override_control = true;
        out.publish_stop = false;
        out.speed = config_.reverse_brake_speed_mps;
        out.yaw = 0.0;
        out.predicted_dist_to_end_m = compute_remaining_dist(false);
        out.reason = "braking_reverse_pulse";
        return out;
      }

      const bool is_still_now =
        in.odom_valid ?
        (std::abs(v_now) <= config_.settled_speed_eps_mps && w_now <= config_.settled_yaw_eps_rps) :
        (brake_elapsed >= config_.stale_odom_settle_sec);
      if (is_still_now) {
        if (settled_start_sec_ < 0.0) {
          settled_start_sec_ = in.now_sec;
        }
        if ((in.now_sec - settled_start_sec_) >= config_.settled_hold_sec ||
            (!in.odom_valid && brake_elapsed >= config_.stale_odom_settle_sec))
        {
          state_ = FinishStopState::SETTLED;
          out.state = FinishStopState::SETTLED;
          out.override_control = true;
          out.publish_stop = true;
          out.permanent_stopped = true;
          out.speed = 0.0;
          out.yaw = 0.0;
          out.predicted_dist_to_end_m = compute_remaining_dist(false);
          out.reason = "settled_confirmed";
          return out;
        }
      } else {
        settled_start_sec_ = -1.0;
      }

      out.state = FinishStopState::BRAKING;
      out.override_control = true;
      out.publish_stop = true;
      out.speed = 0.0;
      out.yaw = 0.0;
      out.predicted_dist_to_end_m = compute_remaining_dist(false);
      out.reason = "braking_zero_hold";
      return out;
    }

    // IDLE -> ARMED gate (map likelihood or yellow_count>=arm_min_yellow_count with yellow+END)
    if (state_ == FinishStopState::IDLE) {
      const bool should_arm =
        (in.finish_zone_likelihood >= config_.arm_finish_likelihood_min) ||
        (in.yellow_count >= config_.arm_min_yellow_count &&
         in.yellow_line_detected && in.obs.valid);
      if (should_arm) {
        state_ = FinishStopState::ARMED;
      } else {
        out.state = FinishStopState::IDLE;
        out.reason = "idle";
        return out;
      }
    }

    // In ARMED or END_LOCKED: accumulate multi-angle END observations and project onto ground.
    if (in.obs.valid) {
      confirm_hits_ += 1;
      last_bar_angle_rad_ = in.obs.bar_angle_rad;
      update_locked_end_pose(in);
    } else {
      confirm_hits_ = std::max(0, confirm_hits_ - 1);
    }

    if (state_ == FinishStopState::ARMED) {
      if (end_lock_valid_ && confirm_hits_ >= config_.lock_confirm_frames) {
        state_ = FinishStopState::END_LOCKED;
      } else if (in.yellow_line_detected && in.obs.valid &&
                 confirm_hits_ >= std::max(2, config_.lock_confirm_frames))
      {
        // Fallback immediate brake when finish yellow line coincides with first strong END observation.
        state_ = FinishStopState::BRAKING;
        brake_start_sec_ = in.now_sec;
        settled_start_sec_ = -1.0;
        out.state = FinishStopState::BRAKING;
        out.override_control = true;
        out.publish_stop = !in.odom_valid || (in.odom_speed_mps <= config_.reverse_cutoff_speed_mps);
        out.speed = out.publish_stop ? 0.0 : config_.reverse_brake_speed_mps;
        out.yaw = 0.0;
        out.reason = "armed_yellow_end_brake";
        return out;
      }
    }

    if (state_ == FinishStopState::END_LOCKED) {
      const double d_rem = compute_remaining_dist(in.obs.valid);
      const double v_est = std::max(
        0.0,
        in.odom_valid ? std::max(in.odom_speed_mps, 0.75 * in.nominal_speed_mps) : in.nominal_speed_mps);
      const double d_brake =
        v_est * config_.reaction_time_s +
        (v_est * v_est) / (2.0 * std::max(0.25, config_.brake_decel_mps2)) +
        config_.stop_margin_m;

      out.predicted_dist_to_end_m = d_rem;
      out.brake_trigger_dist_m = d_brake;
      out.bar_angle_deg = last_bar_angle_rad_ * 57.29577951308232;

      const bool distance_trigger = (d_rem >= -0.25) && (d_rem <= d_brake);
      const bool yellow_assisted_trigger =
        in.yellow_line_detected && (d_rem <= 0.42 || in.obs.valid);

      if (distance_trigger || yellow_assisted_trigger) {
        state_ = FinishStopState::BRAKING;
        brake_start_sec_ = in.now_sec;
        settled_start_sec_ = -1.0;
        out.state = FinishStopState::BRAKING;
        out.override_control = true;
        out.publish_stop = !in.odom_valid || (in.odom_speed_mps <= config_.reverse_cutoff_speed_mps);
        out.speed = out.publish_stop ? 0.0 : config_.reverse_brake_speed_mps;
        out.yaw = 0.0;
        out.reason = distance_trigger ? "predicted_brake_trigger" : "yellow_locked_brake_trigger";
        return out;
      }

      out.state = FinishStopState::END_LOCKED;
      out.override_control = true;
      out.speed = std::min(in.nominal_speed_mps, config_.approach_speed_cap_mps);
      double yaw_cmd = in.nominal_yaw_rps;
      if (in.obs.valid && std::abs(in.obs.bar_angle_rad) > config_.heading_align_deadband_rad) {
        const double align_yaw = std::clamp(
          -config_.heading_align_kp * in.obs.bar_angle_rad,
          -config_.heading_align_max_yaw_rps,
          config_.heading_align_max_yaw_rps);
        yaw_cmd = 0.60 * in.nominal_yaw_rps + align_yaw;
      }
      out.yaw = yaw_cmd;
      out.reason = "end_locked_approaching";
      return out;
    }

    out.state = state_;
    out.override_control = false;
    out.reason = (state_ == FinishStopState::ARMED) ? "armed_scanning_end" : "idle";
    return out;
  }

private:
  FinishStopConfig config_{};
  GroundHomography homography_{};

  FinishStopState state_{FinishStopState::IDLE};
  int confirm_hits_{0};
  bool end_lock_valid_{false};
  double end_rel_wx_{0.0};
  double end_rel_wy_{0.0};
  double last_bar_angle_rad_{0.0};
  double brake_start_sec_{-1.0};
  double settled_start_sec_{-1.0};

  bool prev_raw_odom_valid_{false};
  double prev_raw_x_{0.0};
  double prev_raw_y_{0.0};
  double prev_raw_yaw_{0.0};
  double rel_x_m_{0.0};
  double rel_y_m_{0.0};
  double rel_yaw_rad_{0.0};

  static double normalize_angle(double a)
  {
    while (a > 3.14159265358979323846) a -= 6.28318530717958647692;
    while (a < -3.14159265358979323846) a += 6.28318530717958647692;
    return a;
  }

  void update_relative_odom(const FinishStopInput & in)
  {
    if (!in.odom_valid) {
      prev_raw_odom_valid_ = false;
      return;
    }
    if (!prev_raw_odom_valid_) {
      prev_raw_x_ = in.odom_x_m;
      prev_raw_y_ = in.odom_y_m;
      prev_raw_yaw_ = in.odom_yaw_rad;
      prev_raw_odom_valid_ = true;
      return;
    }
    const double dx = in.odom_x_m - prev_raw_x_;
    const double dy = in.odom_y_m - prev_raw_y_;
    const double step = std::hypot(dx, dy);
    const double dyaw = normalize_angle(in.odom_yaw_rad - prev_raw_yaw_);
    if (step <= config_.ntp_jump_reject_m) {
      rel_x_m_ += dx;
      rel_y_m_ += dy;
    }
    if (std::abs(dyaw) <= 1.2) {
      rel_yaw_rad_ += dyaw;
    }
    prev_raw_x_ = in.odom_x_m;
    prev_raw_y_ = in.odom_y_m;
    prev_raw_yaw_ = in.odom_yaw_rad;
  }

  void update_locked_end_pose(const FinishStopInput & in)
  {
    double x_cam = 0.0;
    double y_left = 0.0;
    bool proj_ok = false;
    if (homography_.valid && homography_.pixel_to_ground(in.obs.bar_u, in.obs.bar_v, &x_cam, &y_left)) {
      if (x_cam >= config_.min_lock_cam_x_m && x_cam <= config_.max_lock_cam_x_m) {
        proj_ok = true;
      }
    }
    if (!proj_ok && in.dist_to_finish_hint_m > 0.05 && in.dist_to_finish_hint_m <= 1.40) {
      x_cam = in.dist_to_finish_hint_m;
      y_left = 0.0;
      proj_ok = true;
    }
    if (!proj_ok) {
      return;
    }

    const double lx = x_cam + config_.front_overhang_m;
    const double ly = y_left;
    const double c = std::cos(rel_yaw_rad_);
    const double s = std::sin(rel_yaw_rad_);
    const double wx = rel_x_m_ + lx * c - ly * s;
    const double wy = rel_y_m_ + lx * s + ly * c;
    if (!end_lock_valid_) {
      end_rel_wx_ = wx;
      end_rel_wy_ = wy;
      end_lock_valid_ = true;
    } else {
      end_rel_wx_ = 0.65 * end_rel_wx_ + 0.35 * wx;
      end_rel_wy_ = 0.65 * end_rel_wy_ + 0.35 * wy;
    }
  }

  double compute_remaining_dist(bool /*obs_valid*/) const
  {
    if (!end_lock_valid_) {
      return -1.0;
    }
    const double dx = end_rel_wx_ - rel_x_m_;
    const double dy = end_rel_wy_ - rel_y_m_;
    const double lx = dx * std::cos(rel_yaw_rad_) + dy * std::sin(rel_yaw_rad_);
    return lx - config_.front_overhang_m;
  }
};

}  // namespace line_follower

#endif  // LINE_FOLLOWER_FINISH_STOP_CONTROLLER_HPP_
