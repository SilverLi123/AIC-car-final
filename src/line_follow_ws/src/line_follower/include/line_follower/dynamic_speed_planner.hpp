#ifndef LINE_FOLLOWER_DYNAMIC_SPEED_PLANNER_HPP_
#define LINE_FOLLOWER_DYNAMIC_SPEED_PLANNER_HPP_

#include <algorithm>
#include <cmath>

namespace line_follower {

enum class SpeedLimiterTag : int {
  CRUISE = 0,
  MAP = 1,
  CURV = 2,
  BRAKE = 3,
  CONE = 4,
  DIGIT = 5,
  FINISH = 6,
  SLEW = 7,
};

inline const char * speed_limiter_tag_name(SpeedLimiterTag t)
{
  switch (t) {
    case SpeedLimiterTag::CRUISE: return "CRUISE";
    case SpeedLimiterTag::MAP:    return "MAP";
    case SpeedLimiterTag::CURV:   return "CURV";
    case SpeedLimiterTag::BRAKE:  return "BRAKE";
    case SpeedLimiterTag::CONE:   return "CONE";
    case SpeedLimiterTag::DIGIT:  return "DIGIT";
    case SpeedLimiterTag::FINISH: return "FINISH";
    case SpeedLimiterTag::SLEW:   return "SLEW";
    default:                      return "UNKNOWN";
  }
}

struct DynamicSpeedConfig {
  double cruise_speed_mps{0.72};
  double min_speed_mps{0.10};
  double max_speed_mps{1.00};
  double max_lat_accel_mps2{0.42};
  double plan_decel_mps2{1.35};
  double max_accel_mps2{1.25};
  double exit_boost_accel_mps2{1.65};
  double brake_margin_m{0.12};
  double digit_speed_cap_mps{0.34};
  double finish_approach_cap_mps{0.32};
  double cone_entry_cap_mps{0.32};
  double curv_gain{4.20};
  double reverse_curve_cap_mps{0.24};
};

struct DynamicSpeedInput {
  double now_sec{0.0};
  double base_target_speed_mps{0.62};
  double near_error{0.0};
  double far_error{0.0};
  double yaw_cmd_rps{0.0};
  bool reverse_curve_active{false};
  bool map_valid{false};
  double map_speed_ratio{1.0};
  double dist_to_next_landmark_m{99.0};
  double next_landmark_target_speed_mps{0.72};
  double finish_zone_likelihood{0.0};
  double dist_to_finish_m{99.0};
  bool cone_active{false};
  double cone_speed_cap_mps{99.0};
  bool digit_slowdown_active{false};
  double digit_speed_cap_override_mps{0.0};
};

struct DynamicSpeedDecision {
  double speed_mps{0.0};
  double v_map{0.0};
  double v_curv{0.0};
  double v_brake{0.0};
  double v_obs{0.0};
  double v_digit{0.0};
  double v_finish{0.0};
  double raw_envelope_mps{0.0};
  SpeedLimiterTag active_limiter{SpeedLimiterTag::CRUISE};
  bool exit_boost_active{false};
};

class DynamicSpeedPlanner {
public:
  DynamicSpeedPlanner() { reset(); }

  void set_config(const DynamicSpeedConfig & cfg) { cfg_ = cfg; }
  const DynamicSpeedConfig & config() const { return cfg_; }

  void reset()
  {
    initialized_ = false;
    last_sec_ = 0.0;
    last_speed_ = 0.0;
    last_limiter_ = SpeedLimiterTag::CRUISE;
    was_in_curve_ = false;
    exit_boost_latched_ = false;
  }

  DynamicSpeedDecision step(const DynamicSpeedInput & in)
  {
    const double min_v = std::max(0.01, cfg_.min_speed_mps);
    const double max_v = std::max(min_v, cfg_.max_speed_mps);
    const double v_cruise = std::clamp(
      (cfg_.cruise_speed_mps > 0.0) ? cfg_.cruise_speed_mps : in.base_target_speed_mps,
      min_v, max_v);

    // 1. MAP channel
    const double v_map = in.map_valid
      ? std::clamp(v_cruise * std::clamp(in.map_speed_ratio, 0.15, 1.25), min_v, v_cruise)
      : v_cruise;

    // 2. CURV channel: lateral acceleration ceiling + S-bend cap
    const double err_mag = std::max(std::abs(in.near_error), std::abs(in.far_error));
    const double err_bend = std::abs(in.far_error - in.near_error);
    const double kappa = std::max(0.0, cfg_.curv_gain * (0.65 * err_mag + 0.55 * err_bend));
    double v_curv = (kappa > 0.05)
      ? std::sqrt(std::max(0.05, cfg_.max_lat_accel_mps2) / kappa)
      : v_cruise;
    if (in.reverse_curve_active) {
      v_curv = std::min(v_curv, cfg_.reverse_curve_cap_mps);
    }
    v_curv = std::clamp(v_curv, min_v, v_cruise);

    // 3. BRAKE channel: kinematic lookahead braking before next map landmark
    const double v_lm = std::clamp(in.next_landmark_target_speed_mps, min_v, v_cruise);
    const double d_eff = std::max(0.0, in.dist_to_next_landmark_m - cfg_.brake_margin_m);
    const double a_plan = std::max(0.10, cfg_.plan_decel_mps2);
    const double v_brake = std::clamp(
      std::sqrt(v_lm * v_lm + 2.0 * a_plan * d_eff), min_v, v_cruise);

    // 4. CONE / obstacle channel
    const double obs_cap = (in.cone_speed_cap_mps > 0.0)
      ? std::min(cfg_.cone_entry_cap_mps, in.cone_speed_cap_mps)
      : cfg_.cone_entry_cap_mps;
    const double v_obs = in.cone_active
      ? std::clamp(obs_cap, min_v, v_cruise)
      : v_cruise;

    // 5. DIGIT approach channel
    const double digit_cap = (in.digit_speed_cap_override_mps > 0.0)
      ? in.digit_speed_cap_override_mps
      : cfg_.digit_speed_cap_mps;
    const double v_digit = in.digit_slowdown_active
      ? std::clamp(digit_cap, min_v, v_cruise)
      : v_cruise;

    // 6. FINISH lookahead channel
    double v_finish = v_cruise;
    if (in.finish_zone_likelihood >= 0.35) {
      const double f_cap = std::clamp(cfg_.finish_approach_cap_mps, min_v, v_cruise);
      const double df_eff = std::max(0.0, in.dist_to_finish_m - cfg_.brake_margin_m);
      v_finish = std::clamp(
        std::sqrt(f_cap * f_cap + 2.0 * a_plan * df_eff), min_v, v_cruise);
    }

    // Min envelope across all channels
    double env = v_cruise;
    SpeedLimiterTag tag = SpeedLimiterTag::CRUISE;
    auto consider = [&](double cand, SpeedLimiterTag ctag) {
      if (cand < env - 1e-6) {
        env = cand;
        tag = ctag;
      }
    };
    consider(v_map, SpeedLimiterTag::MAP);
    consider(v_curv, SpeedLimiterTag::CURV);
    consider(v_brake, SpeedLimiterTag::BRAKE);
    consider(v_obs, SpeedLimiterTag::CONE);
    consider(v_digit, SpeedLimiterTag::DIGIT);
    consider(v_finish, SpeedLimiterTag::FINISH);
    env = std::clamp(env, min_v, max_v);

    // Asymmetric slew & corner-exit boost
    double speed_out = env;
    bool exit_boost = false;
    const bool on_straight =
      (std::abs(in.near_error) < 0.14 && std::abs(in.far_error) < 0.16 &&
       !in.reverse_curve_active);
    if (tag == SpeedLimiterTag::CURV && v_curv < v_cruise - 0.06) {
      was_in_curve_ = true;
      exit_boost_latched_ = false;
    } else if (was_in_curve_ && on_straight && env > last_speed_ + 0.03) {
      exit_boost_latched_ = true;
      was_in_curve_ = false;
    }

    if (!initialized_) {
      initialized_ = true;
      speed_out = env;
    } else {
      const double dt = std::clamp(in.now_sec - last_sec_, 0.005, 0.20);
      if (exit_boost_latched_ && env > last_speed_ + 0.02 && on_straight) {
        exit_boost = true;
      } else {
        exit_boost_latched_ = false;
      }
      const double accel = exit_boost
        ? std::max(cfg_.max_accel_mps2, cfg_.exit_boost_accel_mps2)
        : std::max(0.10, cfg_.max_accel_mps2);
      const double decel = (tag == SpeedLimiterTag::CONE || tag == SpeedLimiterTag::FINISH)
        ? (1.5 * a_plan)
        : a_plan;
      const double max_rise = accel * dt;
      const double max_drop = decel * dt;
      const double slew_clamped = std::clamp(env, last_speed_ - max_drop, last_speed_ + max_rise);
      if (std::abs(slew_clamped - env) > 1e-4 && tag == SpeedLimiterTag::CRUISE) {
        tag = SpeedLimiterTag::SLEW;
      }
      speed_out = std::clamp(slew_clamped, min_v, max_v);
    }

    last_sec_ = in.now_sec;
    last_speed_ = speed_out;
    last_limiter_ = tag;

    DynamicSpeedDecision out;
    out.speed_mps = speed_out;
    out.v_map = v_map;
    out.v_curv = v_curv;
    out.v_brake = v_brake;
    out.v_obs = v_obs;
    out.v_digit = v_digit;
    out.v_finish = v_finish;
    out.raw_envelope_mps = env;
    out.active_limiter = tag;
    out.exit_boost_active = exit_boost;
    return out;
  }

private:
  DynamicSpeedConfig cfg_{};
  bool initialized_{false};
  double last_sec_{0.0};
  double last_speed_{0.0};
  SpeedLimiterTag last_limiter_{SpeedLimiterTag::CRUISE};
  bool was_in_curve_{false};
  bool exit_boost_latched_{false};
};

}  // namespace line_follower

#endif  // LINE_FOLLOWER_DYNAMIC_SPEED_PLANNER_HPP_
