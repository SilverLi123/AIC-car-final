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
  int total_votes{0};
};

inline int choose(const std::vector<Candidate> & candidates, double y_ref)
{
  const auto strong = [](const Candidate & c) {
    return c.confident_votes >= 3 && c.share >= 0.65 && c.confidence >= 0.55 &&
           c.cx >= 0.08 && c.cx <= 0.93;
  };
  const auto pair_peer = [](const Candidate & c) {
    return (c.confident_votes >= 1 || c.total_votes >= 2) && c.share >= 0.50 &&
           c.confidence >= 0.35 && c.cx >= 0.04 && c.cx <= 0.96;
  };
  double nearest_pair = -1.0;
  int selected = -1;
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    const auto & a = candidates[i];
    if (!pair_peer(a)) {
      continue;
    }
    for (std::size_t j = i + 1; j < candidates.size(); ++j) {
      const auto & b = candidates[j];
      if (!pair_peer(b) || std::abs(a.cy - b.cy) > 0.10 || std::abs(a.cx - b.cx) < 0.10 ||
          std::min(a.cy, b.cy) < 0.52 || std::max(a.cy, b.cy) < 0.56)
      {
        continue;
      }
      // At long range both labels can collapse to the same class. Recheck close up.
      if (a.digit == b.digit && std::min(a.cy, b.cy) < y_ref - 0.025) {
        continue;
      }
      const std::size_t w_idx = (a.digit >= b.digit) ? i : j;
      const std::size_t o_idx = (w_idx == i) ? j : i;
      const auto & w_cand = candidates[w_idx];
      const auto & o_cand = candidates[o_idx];
      const bool allow_close_lower_conf_winner =
        strong(o_cand) && std::min(a.cy, b.cy) >= 0.72 && w_cand.confidence >= 0.50;
      if (!strong(w_cand) && !allow_close_lower_conf_winner) {
        continue;
      }
      if (a.cy + b.cy > nearest_pair) {
        nearest_pair = a.cy + b.cy;
        selected = static_cast<int>(w_idx);
      }
    }
  }
  // Conservative solo fallback for bend-occluded D2 pairs where the peer exits camera FOV.
  if (selected < 0) {
    double best_cy = -1.0;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
      const auto & c = candidates[i];
      if (c.digit >= 8 && c.confident_votes >= 6 && c.share >= 0.85 &&
          c.confidence >= 0.78 && c.cy >= 0.62 && c.cx >= 0.22 && c.cx <= 0.78 &&
          c.cy > best_cy)
      {
        best_cy = c.cy;
        selected = static_cast<int>(i);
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
  return normalized_row >= 0.68 && std::abs(center.right) <= 0.045;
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

  double forward_progress(const Pose & pose) const
  {
    const double dx = pose.x - origin.x;
    const double dy = pose.y - origin.y;
    return dx * std::cos(origin.yaw) + dy * std::sin(origin.yaw);
  }

  Crossing check(const Pose & pose) const
  {
    const double heading = pose.yaw - origin.yaw;
    const double dx = pose.x - origin.x;
    const double dy = pose.y - origin.y;
    const double lateral = -dx * std::sin(origin.yaw) + dy * std::cos(origin.yaw);
    const double forward = dx * std::cos(origin.yaw) + dy * std::sin(origin.yaw);
    const double rear_lateral = lateral - rear_offset * std::sin(heading);
    if (std::abs(lateral) > 0.075 || std::abs(rear_lateral) > 0.075 ||
      std::cos(heading) < std::cos(0.25) || forward < -0.03)
    {
      return Crossing::off_course;
    }
    const double rear_forward = forward - rear_offset * std::cos(heading);
    return rear_forward >= goal_ahead ? Crossing::complete : Crossing::in_progress;
  }
};

}  // namespace line_follower::ring_digit
