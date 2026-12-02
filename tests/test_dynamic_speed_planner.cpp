#include "line_follower/dynamic_speed_planner.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

using namespace line_follower;

static void test_straight_cruise_reach()
{
  DynamicSpeedPlanner planner;
  DynamicSpeedInput in;
  in.base_target_speed_mps = 0.60;
  in.near_error = 0.02;
  in.far_error = 0.03;
  in.map_valid = true;
  in.map_speed_ratio = 1.0;
  in.dist_to_next_landmark_m = 5.0;
  in.next_landmark_target_speed_mps = 0.72;

  DynamicSpeedDecision dec;
  for (int i = 0; i < 20; ++i) {
    in.now_sec = i * 0.05;
    dec = planner.step(in);
  }
  assert(dec.active_limiter == SpeedLimiterTag::CRUISE);
  assert(std::abs(dec.speed_mps - 0.72) < 1e-4);
  assert(!dec.exit_boost_active);
  std::cout << "[PASS] test_straight_cruise_reach\n";
}

static void test_curvature_reverse_curve_and_exit_boost()
{
  DynamicSpeedPlanner planner;
  DynamicSpeedInput in;
  in.near_error = 0.0;
  in.far_error = 0.0;
  in.now_sec = 0.0;
  auto d0 = planner.step(in);
  assert(std::abs(d0.speed_mps - 0.72) < 1e-4);

  // Enter sharp curve -> CURV limiter pulls speed down gradually via plan_decel
  in.near_error = 0.45;
  in.far_error = 0.55;
  DynamicSpeedDecision d_curv;
  for (int i = 1; i <= 15; ++i) {
    in.now_sec = i * 0.04;
    d_curv = planner.step(in);
  }
  assert(d_curv.active_limiter == SpeedLimiterTag::CURV);
  assert(d_curv.speed_mps < 0.60);

  // Trigger reverse S-curve -> drops toward reverse_curve_cap_mps (0.24)
  in.reverse_curve_active = true;
  in.near_error = -0.35;
  in.far_error = 0.35;
  DynamicSpeedDecision d_rev;
  for (int i = 16; i <= 30; ++i) {
    in.now_sec = i * 0.04;
    d_rev = planner.step(in);
  }
  assert(d_rev.active_limiter == SpeedLimiterTag::CURV);
  assert(d_rev.speed_mps <= 0.25);

  // Exit curve onto straightaway -> triggers exit_boost_active and ramps at ~1.65 m/s^2
  in.reverse_curve_active = false;
  in.near_error = 0.02;
  in.far_error = 0.03;
  in.now_sec = 31 * 0.04;
  auto d_exit = planner.step(in);
  assert(d_exit.exit_boost_active);
  const double slope = (d_exit.speed_mps - d_rev.speed_mps) / 0.04;
  assert(slope > 1.35);  // strictly faster than normal max_accel (1.25 m/s^2)
  assert(std::abs(slope - 1.65) < 0.05);
  std::cout << "[PASS] test_curvature_reverse_curve_and_exit_boost\n";
}

static void test_lookahead_kinematic_braking()
{
  DynamicSpeedPlanner planner;
  DynamicSpeedInput in;
  in.near_error = 0.01;
  in.far_error = 0.01;
  in.map_valid = true;
  in.map_speed_ratio = 1.0;
  in.next_landmark_target_speed_mps = 0.24;

  // Start far from landmark at cruise (0.72 m/s), then close in
  in.now_sec = 0.0;
  in.dist_to_next_landmark_m = 2.50;
  auto d_far = planner.step(in);
  assert(std::abs(d_far.speed_mps - 0.72) < 1e-4);

  double prev_v = d_far.speed_mps;
  bool saw_brake_limiter = false;
  for (int k = 1; k <= 30; ++k) {
    in.now_sec = k * 0.03;
    in.dist_to_next_landmark_m = std::max(0.05, 0.50 - k * 0.015);
    auto d = planner.step(in);
    assert(d.speed_mps <= prev_v + 1e-6);
    if (d.active_limiter == SpeedLimiterTag::BRAKE) {
      saw_brake_limiter = true;
    }
    prev_v = d.speed_mps;
  }
  assert(saw_brake_limiter);
  assert(prev_v <= 0.27);
  std::cout << "[PASS] test_lookahead_kinematic_braking\n";
}

static void test_cone_digit_finish_channels_and_clamp()
{
  // CONE dominance
  {
    DynamicSpeedPlanner planner;
    DynamicSpeedInput in;
    in.now_sec = 0.0;
    in.cone_active = true;
    in.cone_speed_cap_mps = 0.26;
    auto d = planner.step(in);
    assert(d.active_limiter == SpeedLimiterTag::CONE);
    assert(std::abs(d.speed_mps - 0.26) < 1e-4);
  }
  // DIGIT dominance
  {
    DynamicSpeedPlanner planner;
    DynamicSpeedInput in;
    in.now_sec = 0.0;
    in.digit_slowdown_active = true;
    in.digit_speed_cap_override_mps = 0.30;
    auto d = planner.step(in);
    assert(d.active_limiter == SpeedLimiterTag::DIGIT);
    assert(std::abs(d.speed_mps - 0.30) < 1e-4);
  }
  // FINISH dominance & min/max clamp
  {
    DynamicSpeedPlanner planner;
    DynamicSpeedInput in;
    in.now_sec = 0.0;
    in.finish_zone_likelihood = 0.85;
    in.dist_to_finish_m = 0.08;  // inside margin -> approach cap 0.32
    auto d = planner.step(in);
    assert(d.active_limiter == SpeedLimiterTag::FINISH);
    assert(d.speed_mps >= planner.config().min_speed_mps);
    assert(d.speed_mps <= planner.config().max_speed_mps);
    assert(std::abs(d.speed_mps - 0.32) < 1e-4);
  }
  // Upstream cone speed cap >= 0.32 (e.g. 0.42 m/s) must NOT be crushed to 0.32
  {
    DynamicSpeedPlanner planner;
    DynamicSpeedInput in;
    in.now_sec = 0.0;
    in.cone_active = true;
    in.cone_speed_cap_mps = 0.42;
    auto d = planner.step(in);
    assert(d.active_limiter == SpeedLimiterTag::CONE);
    assert(std::abs(d.speed_mps - 0.42) < 1e-4);
  }
  std::cout << "[PASS] test_cone_digit_finish_channels_and_clamp\n";
}

int main()
{
  test_straight_cruise_reach();
  test_curvature_reverse_curve_and_exit_boost();
  test_lookahead_kinematic_braking();
  test_cone_digit_finish_channels_and_clamp();
  std::cout << "ALL 4 DYNAMIC SPEED PLANNER TESTS PASSED.\n";
  return 0;
}
