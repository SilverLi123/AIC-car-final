#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "line_follower/cmd_mux_smoother.hpp"
#include "line_follower/ring_digit_pass.hpp"
#include "line_follower/ring_opt_helpers.hpp"

using line_follower::CmdMuxSmoother;
using line_follower::MuxSource;
using line_follower::MuxSmootherConfig;
namespace rd = line_follower::ring_digit;

namespace
{

bool approx(double a, double b, double tol = 1e-6)
{
  return std::abs(a - b) <= tol;
}

void test_mux_smoother_disabled_passthrough()
{
  CmdMuxSmoother smoother;
  const auto a = smoother.apply(MuxSource::Low, 1.0, 0.66, 0.45);
  assert(approx(a.linear_x, 0.66) && approx(a.angular_z, 0.45));
  const auto b = smoother.apply(MuxSource::High, 1.03, 0.30, -0.82);
  assert(approx(b.linear_x, 0.30) && approx(b.angular_z, -0.82));
}

void test_mux_smoother_switch_slew_and_stop_bypass()
{
  CmdMuxSmoother smoother(MuxSmootherConfig{0.22, 2.2, 5.0});

  // Steady Low source passes directly.
  const auto l1 = smoother.apply(MuxSource::Low, 1.00, 0.66, 0.20);
  assert(approx(l1.linear_x, 0.66) && approx(l1.angular_z, 0.20));

  // Switch Low -> High: deceleration passes immediately (zero brake lag), yaw ramps smoothly
  // (dt=0.05 -> max_dw=0.25).
  const auto h1 = smoother.apply(MuxSource::High, 1.05, 0.34, -0.80);
  assert(approx(h1.linear_x, 0.34) && approx(h1.angular_z, -0.05));

  // Switch High -> Low after straight roll ends: upward speed & yaw clamp smoothly back to follower.
  const auto h2 = smoother.apply(MuxSource::High, 1.30, 0.34, 0.00);
  assert(approx(h2.linear_x, 0.34) && approx(h2.angular_z, 0.00));

  const auto l2 = smoother.apply(MuxSource::Low, 1.35, 0.66, 1.20);
  assert(approx(l2.linear_x, 0.45) && approx(l2.angular_z, 0.25));

  // Low -> Avoid passes immediately with ZERO entry lag on linear braking and dodge yaw.
  const auto av1 = smoother.apply(MuxSource::Avoid, 1.70, 0.26, -1.10);
  assert(approx(av1.linear_x, 0.26) && approx(av1.angular_z, -1.10));

  // Avoid -> Low enters smooth handoff (dt=0.04 -> max_dv=0.088, max_dw=0.20).
  const auto l3 = smoother.apply(MuxSource::Low, 1.74, 0.64, 0.60);
  assert(approx(l3.linear_x, 0.348) && approx(l3.angular_z, -0.90));

  // Low -> Blend also passes immediately with ZERO lag even while a Low handoff is active.
  const auto bl1 = smoother.apply(MuxSource::Blend, 1.78, 0.28, -0.95);
  assert(approx(bl1.linear_x, 0.28) && approx(bl1.angular_z, -0.95));

  // Stop command bypasses handoff immediately with zero slew clamp and resets handoff window.
  const auto st = smoother.apply(MuxSource::Stop, 2.05, -0.40, 0.00);
  assert(approx(st.linear_x, -0.40) && approx(st.angular_z, 0.00));
}

void test_ring_digit_early_d2_selection_and_guards()
{
  // D2 entering right edge (cx=0.91, cy=0.57) paired with peer at cy=0.55 should be accepted.
  std::vector<rd::Candidate> cands = {
    {6, 0.22, 0.55, 0.65, 0.80, 3, 4},
    {8, 0.91, 0.57, 0.72, 0.85, 3, 4},
  };
  assert(rd::choose(cands, 0.58) == 1);

  // Far identical classes below y_ref - 0.025 remain rejected.
  std::vector<rd::Candidate> same_far = {
    {8, 0.25, 0.56, 0.80, 0.90, 4, 4},
    {8, 0.75, 0.56, 0.80, 0.90, 4, 4},
  };
  assert(rd::choose(same_far, 0.62) == -1);

  // Weak noise on winner without close lower-conf peer rule stays rejected.
  std::vector<rd::Candidate> weak_winner = {
    {6, 0.25, 0.55, 0.80, 0.90, 4, 4},
    {8, 0.80, 0.56, 0.45, 0.50, 1, 2},
  };
  assert(rd::choose(weak_winner, 0.58) == -1);

  // Border peer at cx=0.04 paired with 8 at cx=0.27 should select 8.
  std::vector<rd::Candidate> border_peer = {
    {7, 0.04, 0.58, 0.49, 0.60, 2, 3},
    {8, 0.27, 0.55, 0.71, 0.80, 3, 4},
  };
  assert(rd::choose(border_peer, 0.62) == 1);

  // Extreme-edge noise at cx=0.02 must be rejected.
  std::vector<rd::Candidate> extreme_edge_peer = {
    {7, 0.02, 0.58, 0.49, 0.60, 2, 3},
    {8, 0.27, 0.55, 0.71, 0.80, 3, 4},
  };
  assert(rd::choose(extreme_edge_peer, 0.62) == -1);

  // Solo rock-solid 8 in-lane (peer occluded out of FOV) should select 8.
  std::vector<rd::Candidate> solo_8 = {
    {8, 0.26, 0.63, 0.85, 0.90, 6, 6},
  };
  assert(rd::choose(solo_8, 0.62) == 0);

  // Edge solo 8 at cx=0.12 must NOT trigger solo fallback.
  std::vector<rd::Candidate> edge_solo_8 = {
    {8, 0.12, 0.63, 0.85, 0.90, 6, 6},
  };
  assert(rd::choose(edge_solo_8, 0.62) == -1);

  // Solo non-max digit (e.g., 6) must NOT trigger solo fallback.
  std::vector<rd::Candidate> solo_6 = {
    {6, 0.26, 0.63, 0.85, 0.90, 6, 6},
  };
  assert(rd::choose(solo_6, 0.62) == -1);
}

void test_clearance_forward_progress()
{
  const double yaw = M_PI / 4.0;
  const rd::Clearance clr{rd::Pose{1.0, 2.0, yaw}, 0.45, 0.07};

  const double dist = 0.12;
  const rd::Pose p{1.0 + dist * std::cos(yaw), 2.0 + dist * std::sin(yaw), yaw};
  assert(approx(clr.forward_progress(p), 0.12, 1e-6));
  assert(clr.check(p) == rd::Crossing::in_progress);
}

void test_ring_opt_helpers()
{
  // 1. Lateral acceleration curve speed cap: disabled passthrough vs gentle/medium/sharp curves.
  assert(approx(line_follower::compute_lat_accel_curve_speed(1.2, 0.25, 0.0, 0.29, 0.68), 0.68));
  assert(approx(line_follower::compute_lat_accel_curve_speed(0.10, 0.05, 0.48, 0.29, 0.68), 0.68));
  // yaw=0.96, 2.4*0.20=0.48 -> 0.48 / 0.96 = 0.50 m/s
  assert(approx(line_follower::compute_lat_accel_curve_speed(0.96, 0.20, 0.48, 0.29, 0.68), 0.50));
  // Sharp apex clamped to floor
  assert(approx(line_follower::compute_lat_accel_curve_speed(1.90, 0.35, 0.48, 0.29, 0.68), 0.29));

  // 2. Soft digit edge guard: disabled passthrough, outward attenuated, inward untouched.
  assert(approx(line_follower::apply_digit_soft_edge_guard(0.70, 0.16, 0.0, 0.0), 0.70));
  // Near left line (lane_err > 0) turning left (+yaw): attenuated halfway in [0.10, 0.18].
  assert(approx(line_follower::apply_digit_soft_edge_guard(0.76, 0.14, 0.10, 0.18), 0.38));
  // Saturated at >= soft_full.
  assert(approx(line_follower::apply_digit_soft_edge_guard(-0.76, -0.20, 0.10, 0.18), 0.0));
  // Turning BACK toward center from right edge (lane_err=-0.18, yaw=+0.76): never attenuated!
  assert(approx(line_follower::apply_digit_soft_edge_guard(0.76, -0.18, 0.10, 0.18), 0.76));

  // 3. Clean-brake early yellow resume gating.
  assert(!line_follower::should_early_resume_yellow_stop(true, false, true, true, 0.06, 0.10, 5, 3, 0));
  assert(!line_follower::should_early_resume_yellow_stop(true, false, false, false, 0.06, 0.10, 5, 3, 0));
  assert(!line_follower::should_early_resume_yellow_stop(true, false, false, true, 0.06, 0.10, 5, 3, 1));
  assert(!line_follower::should_early_resume_yellow_stop(true, false, false, true, 0.06, 0.10, 2, 3, 0));
  assert(!line_follower::should_early_resume_yellow_stop(true, false, false, true, 0.06, 0.04, 5, 3, 0));
  assert(line_follower::should_early_resume_yellow_stop(true, false, false, true, 0.06, 0.06, 5, 3, 0));
}

}  // namespace

int main()
{
  test_mux_smoother_disabled_passthrough();
  test_mux_smoother_switch_slew_and_stop_bypass();
  test_ring_digit_early_d2_selection_and_guards();
  test_clearance_forward_progress();
  test_ring_opt_helpers();
  std::cout << "ALL_RING_S060_OPT_V6_UNIT_TESTS_PASSED\n";
  return 0;
}
