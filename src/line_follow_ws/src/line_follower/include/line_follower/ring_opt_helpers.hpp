#pragma once

#include <algorithm>
#include <cmath>

namespace line_follower
{

/**
 * @brief Computes forward speed cap from desired curvature and lateral-acceleration limit.
 */
inline double compute_lat_accel_curve_speed(
  double yaw_cmd, double curve_level, double max_lat_accel,
  double floor_speed, double max_speed)
{
  if (max_lat_accel <= 0.0) {
    return max_speed;
  }
  const double eff_yaw = std::max({0.45, std::abs(yaw_cmd), 2.4 * std::max(0.0, curve_level)});
  return std::clamp(max_lat_accel / eff_yaw, floor_speed, max_speed);
}

/**
 * @brief Attenuates outward digit-approach steering near lane borders while leaving
 * recovery steering back toward center untouched.
 */
inline double apply_digit_soft_edge_guard(
  double raw_yaw, double lane_err, double soft_start, double soft_full)
{
  if (soft_start <= 0.0 || soft_full <= soft_start) {
    return raw_yaw;
  }
  if (lane_err * raw_yaw <= 0.0) {
    return raw_yaw;
  }
  const double t = std::clamp(
    (std::abs(lane_err) - soft_start) / (soft_full - soft_start), 0.0, 1.0);
  return raw_yaw * (1.0 - t);
}

/**
 * @brief Allows resuming from non-finish yellow stops shortly after a clean reverse brake
 * has reduced speed below cutoff.
 */
inline bool should_early_resume_yellow_stop(
  bool yellow_stop_active, bool permanent_stop, bool reverse_brake_active,
  bool stopped_cleanly, double resume_after_brake_sec, double elapsed_since_brake_end,
  int stop_frames_seen, int min_finish_frames, int visual_finish_hits)
{
  return yellow_stop_active && !permanent_stop && !reverse_brake_active && stopped_cleanly &&
         resume_after_brake_sec > 0.0 && elapsed_since_brake_end >= resume_after_brake_sec &&
         stop_frames_seen >= std::max(3, min_finish_frames) && visual_finish_hits == 0;
}

}  // namespace line_follower
