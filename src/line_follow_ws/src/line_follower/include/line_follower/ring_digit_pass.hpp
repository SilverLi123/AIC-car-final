#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

namespace line_follower::ring_digit
{

struct Candidate
{
  int digit;
  double cx;
  double cy;
  double confidence;
  double share;
  int confident_votes;
};

inline int choose(const std::vector<Candidate> & candidates, double y_ref)
{
  const auto stable = [](const Candidate & c) {
    return c.confident_votes >= 4 && c.share >= 0.70 && c.confidence >= 0.60 &&
           c.cx >= 0.10 && c.cx <= 0.90;
  };
  double nearest_pair = -1.0;
  int selected = -1;
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    const auto & a = candidates[i];
    if (!stable(a)) {
      continue;
    }
    for (std::size_t j = i + 1; j < candidates.size(); ++j) {
      const auto & b = candidates[j];
      if (!stable(b) || std::abs(a.cy - b.cy) > 0.05 || std::abs(a.cx - b.cx) < 0.10) {
        continue;
      }
      // At long range both labels can collapse to the same class. Recheck close up.
      if (a.digit == b.digit && std::min(a.cy, b.cy) < y_ref - 0.025) {
        continue;
      }
      if (a.cy + b.cy > nearest_pair) {
        nearest_pair = a.cy + b.cy;
        selected = static_cast<int>(a.digit >= b.digit ? i : j);
      }
    }
  }
  return selected;
}

inline double pixel_match_error(double cx, double cy, double previous_x, double previous_y)
{
  const double dx = cx - previous_x;
  const double dy = cy - previous_y;
  if (std::abs(dx) > 0.13 || dy < -0.05 || dy > 0.17) {
    return std::numeric_limits<double>::infinity();
  }
  return std::hypot(dx, dy);
}

struct GroundPoint
{
  double right;
  double forward;
};

inline bool ready_to_roll(double normalized_row, const GroundPoint & center)
{
  return normalized_row >= 0.70 && std::abs(center.right) <= 0.018;
}

inline double damped_error(double error, double horizontal_rate)
{
  return error + std::clamp(0.12 * horizontal_rate, -0.07, 0.07);
}

struct GroundProjection
{
  std::array<double, 9> h{};
  double min_row;
  double max_row;
  double min_range;
  double max_range;

  std::optional<GroundPoint> project(double x, double y) const
  {
    if (!std::isfinite(x) || !std::isfinite(y) || y < min_row || y > max_row) {
      return std::nullopt;
    }
    const double w = h[6] * x + h[7] * y + h[8];
    if (!std::isfinite(w) || std::abs(w) < 1e-8) {
      return std::nullopt;
    }
    const double right = (h[0] * x + h[1] * y + h[2]) / w;
    const double forward = (h[3] * x + h[4] * y + h[5]) / w;
    if (!std::isfinite(right) || !std::isfinite(forward) ||
      forward < min_range || forward > max_range)
    {
      return std::nullopt;
    }
    return GroundPoint{right, forward};
  }
};

struct Pose
{
  double x;
  double y;
  double yaw;
};

enum class Crossing {in_progress, complete, off_course};

struct Clearance
{
  Pose origin;
  double goal_ahead;
  double rear_offset;

  Crossing check(const Pose & pose) const
  {
    const double heading = pose.yaw - origin.yaw;
    const double dx = pose.x - origin.x;
    const double dy = pose.y - origin.y;
    const double lateral = -dx * std::sin(origin.yaw) + dy * std::cos(origin.yaw);
    const double forward = dx * std::cos(origin.yaw) + dy * std::sin(origin.yaw);
    const double rear_lateral = lateral - rear_offset * std::sin(heading);
    if (std::abs(lateral) > 0.045 || std::abs(rear_lateral) > 0.045 ||
      std::cos(heading) < std::cos(0.25) || forward < -0.03)
    {
      return Crossing::off_course;
    }
    const double rear_forward = forward - rear_offset * std::cos(heading);
    return rear_forward >= goal_ahead ? Crossing::complete : Crossing::in_progress;
  }
};

}  // namespace line_follower::ring_digit
