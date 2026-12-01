#include "line_follower/fork_map_memory.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

using line_follower::ForkBranch;
using line_follower::ForkMapConfig;
using line_follower::ForkMapInput;
using line_follower::ForkMapMemory;
using line_follower::ForkMapSnapshot;
using line_follower::ForkSegment;

namespace {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

void step_segment(
  ForkMapMemory & mem,
  double & dist_m,
  double & yaw_rad,
  double delta_dist_m,
  double delta_yaw_deg,
  int steps,
  bool det_right = false,
  bool red_avoid = false,
  bool line_lost = false)
{
  const double ds = delta_dist_m / static_cast<double>(steps);
  const double dy = (delta_yaw_deg * kDegToRad) / static_cast<double>(steps);
  const double v = 0.45;
  const double dt = (ds > 1e-6) ? (ds / v) : 0.05;
  const double wz = dy / std::max(dt, 1e-3);

  for (int i = 0; i < steps; ++i) {
    dist_m += ds;
    yaw_rad += dy;
    ForkMapInput in;
    in.total_dist_m = dist_m;
    in.unwrapped_yaw_rad = yaw_rad;
    in.linear_speed_mps = v;
    in.angular_z_rps = wz;
    in.det_right_active = det_right && (i < 4);
    in.red_avoid_active = red_avoid;
    in.line_lost = line_lost;
    mem.update(in);
  }
}

void test_fork1_does_not_arm_tmerge()
{
  ForkMapMemory mem;
  double s = 0.0;
  double y = 0.0;
  mem.reset_lap(s, y, false);

  step_segment(mem, s, y, 0.83, 0.0, 20);
  mem.on_yellow_line(1, s);
  step_segment(mem, s, y, 1.02, 0.0, 25);  // s ≈ 1.85m (Fork 1)
  step_segment(mem, s, y, 0.45, -14.0, 12, true);  // Fork 1 det right, small yaw
  assert(mem.snapshot().branch == ForkBranch::UNKNOWN);
  assert(!mem.snapshot().arm_tmerge);

  step_segment(mem, s, y, 0.35, 8.0, 10);  // s ≈ 2.65m (past Fork 1 -> transit)
  assert(mem.snapshot().segment == ForkSegment::TRANSIT_TO_FORK2 ||
         mem.snapshot().segment == ForkSegment::FORK2_DECISION);
  assert(mem.snapshot().branch == ForkBranch::UNKNOWN);
  assert(!mem.snapshot().arm_tmerge);
}

void run_inner_shortcut_case(int yellow_mode, bool allow_det_right)
{
  ForkMapMemory mem;
  double s = 0.0;
  double y = 0.0;
  mem.reset_lap(s, y, false);

  // Start -> Fork 1
  step_segment(mem, s, y, 0.83, 0.0, 20);
  if (yellow_mode == 2 || yellow_mode == 3) {
    mem.on_yellow_line(1, s);
  }
  if (yellow_mode == 3) {
    // Extra spurious yellow detection mid-straight
    step_segment(mem, s, y, 0.40, 0.0, 10);
    mem.on_yellow_line(2, s);
    step_segment(mem, s, y, 0.62, 0.0, 15);
  } else {
    step_segment(mem, s, y, 1.02, 0.0, 25);
  }
  // Fork 1
  step_segment(mem, s, y, 0.70, 5.0, 18, allow_det_right);
  assert(!mem.snapshot().arm_tmerge);

  // Yellow #2 region (s ≈ 2.55m)
  if (yellow_mode >= 1) {
    mem.on_yellow_line(yellow_mode == 3 ? 3 : yellow_mode, s);
  }

  // Transit to Fork 2 (s ≈ 2.95m)
  step_segment(mem, s, y, 0.40, 0.0, 10);
  // Fork 2 inner shortcut: -72 deg over 0.85m
  step_segment(mem, s, y, 0.85, -72.0, 22, allow_det_right);

  const auto & snap = mem.snapshot();
  assert(snap.calibrated_lap_dist_m < 4.10);
  assert(snap.branch == ForkBranch::INNER_SHORTCUT);
  assert(snap.arm_tmerge);
  assert(snap.segment == ForkSegment::INNER_APPROACH_T);
}

void test_inner_shortcut_yellow_and_det_fault_tolerance()
{
  run_inner_shortcut_case(2, true);   // normal yellow=2 + det
  run_inner_shortcut_case(1, true);   // yellow=1 fault
  run_inner_shortcut_case(3, true);   // yellow=3 spurious extra line
  run_inner_shortcut_case(0, false);  // yellow=0 + det=none completely blind fallback
  run_inner_shortcut_case(2, false);  // det=none at Fork 2
}

void test_outer_peninsula_never_arms_tmerge()
{
  ForkMapMemory mem;
  double s = 0.0;
  double y = 0.0;
  mem.reset_lap(s, y, false);

  step_segment(mem, s, y, 0.83, 0.0, 20);
  mem.on_yellow_line(1, s);
  step_segment(mem, s, y, 1.02, 0.0, 25);
  step_segment(mem, s, y, 0.71, 4.0, 18, true);
  mem.on_yellow_line(2, s);
  step_segment(mem, s, y, 0.40, 0.0, 10);  // s ≈ 2.96m (Fork 2)

  // Outer Peninsula entry [2.96 -> 3.90]: gentle -14 deg over 0.94m
  step_segment(mem, s, y, 0.94, -14.0, 24, true);
  assert(mem.snapshot().branch == ForkBranch::OUTER_PENINSULA);
  assert(!mem.snapshot().arm_tmerge);

  // Even when the outer peninsula later bends sharply around s=3.9->5.5m (-90 deg),
  // arm_tmerge MUST stay false for the rest of the lap!
  for (int k = 0; k < 20; ++k) {
    step_segment(mem, s, y, 0.30, -15.0, 8, false);
    assert(mem.snapshot().branch == ForkBranch::OUTER_PENINSULA);
    assert(!mem.snapshot().arm_tmerge);
  }
}

void test_red_avoid_oscillation_vs_midcurve_cone()
{
  // A) Oscillatory red-cone S-dodge at Fork 2 distance -> NOT inner shortcut
  {
    ForkMapMemory mem;
    double s = 0.0;
    double y = 0.0;
    mem.reset_lap(s, y, false);

    step_segment(mem, s, y, 2.90, 0.0, 60);
    // S-dodge: -40 deg right around cone, then +45 deg back onto outer track
    step_segment(mem, s, y, 0.35, -40.0, 10, false, true);
    step_segment(mem, s, y, 0.35, 45.0, 10, false, true);
    assert(mem.snapshot().branch != ForkBranch::INNER_SHORTCUT);
    assert(!mem.snapshot().arm_tmerge);
  }

  // B) Real inner shortcut WITH a mid-curve red cone (matches bags 192509 / 202320 / 225339)
  {
    ForkMapMemory mem;
    double s = 0.0;
    double y = 0.0;
    mem.reset_lap(s, y, false);

    step_segment(mem, s, y, 2.95, 0.0, 60);
    step_segment(mem, s, y, 0.85, -75.0, 22, true, true);
    assert(mem.snapshot().branch == ForkBranch::INNER_SHORTCUT);
    assert(mem.snapshot().arm_tmerge);
  }
}

void test_multilap_reset_and_advisories()
{
  ForkMapMemory mem;
  double s = 0.0;
  double y = 0.0;
  mem.reset_lap(s, y, false);

  // Reach inner shortcut & lost-line / pre-slowdown advisories
  step_segment(mem, s, y, 2.95, 0.0, 60);
  step_segment(mem, s, y, 0.85, -74.0, 22, true, false);
  assert(mem.snapshot().arm_tmerge);
  assert(mem.snapshot().pre_slowdown_advisory);
  assert(mem.snapshot().pre_slowdown_target_speed_ratio < 1.0);
  assert(mem.snapshot().red_avoid_curve_bias_dir == -1);

  // Lost line while in INNER_APPROACH_T gives right search hint (-1)
  step_segment(mem, s, y, 0.05, -2.0, 2, false, false, true);
  assert(mem.snapshot().lost_line_recovery_hint_dir == -1);

  // T-merge execution & completion -> POST_MERGE_LOOP -> Yellow #3 -> FINISH_APPROACH
  {
    ForkMapInput tin;
    tin.total_dist_m = s + 0.15;
    tin.unwrapped_yaw_rad = y + 25.0 * kDegToRad;
    tin.linear_speed_mps = 0.29;
    tin.t_merge_triggered = true;
    s = tin.total_dist_m;
    y = tin.unwrapped_yaw_rad;
    mem.update(tin);
    assert(mem.snapshot().segment == ForkSegment::T_MERGE_EXEC);
    assert(mem.snapshot().red_avoid_curve_bias_dir == 1);

    tin.total_dist_m = s + 0.35;
    tin.unwrapped_yaw_rad = y + 40.0 * kDegToRad;
    tin.t_merge_triggered = false;
    tin.t_merge_completed = true;
    s = tin.total_dist_m;
    y = tin.unwrapped_yaw_rad;
    mem.update(tin);
    assert(!mem.snapshot().arm_tmerge);
    assert(mem.snapshot().segment == ForkSegment::POST_MERGE_LOOP);
  }

  // Advance to Yellow #3 & finish approach
  step_segment(mem, s, y, 2.30, -80.0, 40);
  mem.on_yellow_line(3, s);
  step_segment(mem, s, y, 1.80, -30.0, 35);
  assert(mem.snapshot().segment == ForkSegment::FINISH_APPROACH);
  assert(mem.snapshot().finish_zone_likelihood >= 0.50);
  assert(mem.snapshot().pre_slowdown_advisory);

  // Lap 2 reset
  mem.reset_lap(s, y, true);
  const auto & l2 = mem.snapshot();
  assert(l2.lap_index == 2);
  assert(l2.segment == ForkSegment::START_CORRIDOR);
  assert(l2.branch == ForkBranch::UNKNOWN);
  assert(!l2.arm_tmerge);
  assert(l2.yellow_seen_count == 0);
  assert(std::abs(l2.lap_dist_m) < 1e-6);
}

void test_missing_yellow2_still_arms_inner_and_marks_finish_bend()
{
  // A) Inner shortcut with Yellow #2 completely removed (only Yellow #1 and Yellow #3 exist)
  {
    ForkMapMemory mem;
    double s = 0.0;
    double y = 0.0;
    mem.reset_lap(s, y, false);

    step_segment(mem, s, y, 0.83, 0.0, 20);
    mem.on_yellow_line(1, s);  // Yellow #1 only
    step_segment(mem, s, y, 1.02, 0.0, 25);  // Fork 1
    step_segment(mem, s, y, 1.10, 0.0, 26, true);  // Transit past removed Yellow #2 to Fork 2 (s ~ 2.95m)
    step_segment(mem, s, y, 0.48, -46.0, 14, true);  // Inner shortcut right turn (~3.43m)
    assert(mem.snapshot().branch == ForkBranch::INNER_SHORTCUT);
    assert(mem.snapshot().arm_tmerge);
    assert(mem.snapshot().segment == ForkSegment::INNER_APPROACH_T);

    // Advance toward T-wall -> pre_slowdown_advisory must trigger before reaching T-wall
    step_segment(mem, s, y, 0.45, 0.0, 12);
    assert(mem.snapshot().pre_slowdown_advisory);

    // Complete T-merge & advance to Yellow #3 (total yellow count is 2 instead of 3)
    ForkMapInput tin;
    tin.total_dist_m = s + 0.35;
    tin.unwrapped_yaw_rad = y + 75.0 * kDegToRad;
    tin.linear_speed_mps = 0.32;
    tin.t_merge_completed = true;
    s = tin.total_dist_m;
    y = tin.unwrapped_yaw_rad;
    mem.update(tin);
    assert(!mem.snapshot().arm_tmerge);

    step_segment(mem, s, y, 2.25, -45.0, 45);  // s ~ 6.48m -> Yellow #3
    mem.on_yellow_line(2, s);
    step_segment(mem, s, y, 0.10, 0.0, 3);
    assert(mem.snapshot().finish_zone_likelihood >= 0.25);
  }

  // B) Outer peninsula with Yellow #2 completely removed
  {
    ForkMapMemory mem;
    double s = 0.0;
    double y = 0.0;
    mem.reset_lap(s, y, false);

    step_segment(mem, s, y, 0.83, 0.0, 20);
    mem.on_yellow_line(1, s);
    step_segment(mem, s, y, 2.12, 0.0, 50, false);  // Fork 1 + transit past removed Yellow #2
    step_segment(mem, s, y, 1.15, -14.0, 28, false);  // Gentle outer entry past 4.05m decision horizon
    assert(mem.snapshot().branch == ForkBranch::OUTER_PENINSULA);
    assert(!mem.snapshot().arm_tmerge);

    step_segment(mem, s, y, 4.24, -180.0, 80);  // s ~ 8.34m -> Yellow #3
    mem.on_yellow_line(2, s);
    step_segment(mem, s, y, 0.10, 0.0, 3);
    assert(mem.snapshot().finish_zone_likelihood >= 0.25);
  }
}

}  // namespace

int main()
{
  test_fork1_does_not_arm_tmerge();
  test_inner_shortcut_yellow_and_det_fault_tolerance();
  test_outer_peninsula_never_arms_tmerge();
  test_red_avoid_oscillation_vs_midcurve_cone();
  test_multilap_reset_and_advisories();
  test_missing_yellow2_still_arms_inner_and_marks_finish_bend();
  std::cout << "ALL 6 FORK MAP MEMORY TESTS PASSED." << std::endl;
  return 0;
}
