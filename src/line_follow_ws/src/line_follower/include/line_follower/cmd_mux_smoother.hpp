#pragma once

#include <algorithm>
#include <cmath>

namespace line_follower
{

enum class MuxSource
{
  None,
  Stop,
  Avoid,
  High,
  Blend,
  Low,
};

struct MuxSmootherConfig
{
  double handoff_duration_sec{0.0};
  double linear_slew_rate{0.0};
  double angular_slew_rate{0.0};
};

struct MuxTwist
{
  double linear_x{0.0};
  double angular_z{0.0};
};

/**
 * @brief Smooths source-switch transitions between follower, avoid, and digit mux channels
 * while bypassing stop/brake commands immediately.
 */
class CmdMuxSmoother
{
public:
  CmdMuxSmoother() = default;
  explicit CmdMuxSmoother(const MuxSmootherConfig & cfg)
  : cfg_(cfg)
  {
  }

  void set_config(const MuxSmootherConfig & cfg)
  {
    cfg_ = cfg;
  }

  MuxTwist apply(MuxSource source, double now_sec, double linear_x, double angular_z)
  {
    // Obstacle avoidance and stop/brake channels must execute immediately with zero entry lag.
    if (source == MuxSource::Stop || source == MuxSource::Avoid || source == MuxSource::Blend) {
      last_source_ = source;
      handoff_until_ = -1.0;
      last_out_ = MuxTwist{linear_x, angular_z};
      last_time_ = now_sec;
      has_output_ = true;
      return last_out_;
    }

    if (has_output_ && source != last_source_ && last_source_ != MuxSource::None &&
      cfg_.handoff_duration_sec > 0.0)
    {
      handoff_until_ = now_sec + cfg_.handoff_duration_sec;
    }

    MuxTwist out{linear_x, angular_z};
    if (has_output_ && std::isfinite(now_sec) && std::isfinite(last_time_) &&
      now_sec < handoff_until_)
    {
      const double dt = std::clamp(now_sec - last_time_, 0.005, 0.10);
      // Never delay braking during handoff; only smooth upward acceleration back to cruise.
      if (cfg_.linear_slew_rate > 0.0 && out.linear_x > last_out_.linear_x) {
        const double max_dv = cfg_.linear_slew_rate * dt;
        out.linear_x = std::min(out.linear_x, last_out_.linear_x + max_dv);
      }
      if (cfg_.angular_slew_rate > 0.0) {
        const double max_dw = cfg_.angular_slew_rate * dt;
        out.angular_z = std::clamp(
          out.angular_z, last_out_.angular_z - max_dw, last_out_.angular_z + max_dw);
      }
    }

    last_source_ = source;
    last_out_ = out;
    last_time_ = now_sec;
    has_output_ = true;
    return out;
  }

private:
  MuxSmootherConfig cfg_{};
  MuxSource last_source_{MuxSource::None};
  MuxTwist last_out_{};
  double last_time_{0.0};
  double handoff_until_{-1.0};
  bool has_output_{false};
};

}  // namespace line_follower
