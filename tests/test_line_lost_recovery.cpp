#include "line_follower/line_lost_recovery.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

using namespace line_follower;

static void test_history_and_map_hint_fusion()
{
  // Case 1a: Left curve history without strong map hint -> coasts left (+yaw)
  {
    LineLostRecovery rec;
    for (int i = 0; i < 6; ++i) {
      LineLostStepInput in;
      in.now_sec = i * 0.05;
      in.line_detected = true;
      in.near_error = -0.35;
      in.far_error = -0.45;
      in.nominal_speed_mps = 0.45;
      in.nominal_yaw_rps = 0.90;
      in.odom_valid = true;
      in.odom_total_dist_m = i * 0.022;
      in.odom_yaw_rad = i * 0.045;
      auto d = rec.step(in);
      assert(d.phase == LineLostPhase::TRACKING);
      assert(!d.override_control);
    }

    LineLostStepInput lost;
    lost.now_sec = 0.30;
    lost.line_detected = false;
    lost.odom_valid = true;
    lost.odom_total_dist_m = 0.132;
    lost.odom_yaw_rad = 0.27;
    auto d1 = rec.step(lost);
    assert(d1.phase == LineLostPhase::COAST_TRAJ);
    assert(d1.override_control);
    assert(!d1.publish_stop);
    assert(d1.chosen_dir == 1);
    assert(d1.yaw > 0.30);

    // Move past coast_duration_sec (0.55s) into ACTIVE_SEARCH
    lost.now_sec = 0.95;
    lost.odom_total_dist_m = 0.27;
    lost.odom_yaw_rad = 0.60;
    auto d2 = rec.step(lost);
    assert(d2.phase == LineLostPhase::ACTIVE_SEARCH);
    assert(d2.chosen_dir == 1);
    assert(d2.yaw > 0.50);
  }

  // Case 1b: Ambiguous straight history + strong right map hint (-1) -> coasts/searches right (-yaw)
  {
    LineLostRecovery rec;
    for (int i = 0; i < 5; ++i) {
      LineLostStepInput in;
      in.now_sec = i * 0.05;
      in.line_detected = true;
      in.near_error = 0.02;
      in.far_error = 0.04;
      in.nominal_speed_mps = 0.50;
      in.nominal_yaw_rps = -0.04;
      in.odom_valid = true;
      in.odom_total_dist_m = i * 0.025;
      in.map_hint_valid = true;
      in.map_hint_dir = -1;
      rec.step(in);
    }
    LineLostStepInput lost;
    lost.now_sec = 0.30;
    lost.line_detected = false;
    lost.odom_valid = true;
    lost.odom_total_dist_m = 0.125;
    lost.map_hint_valid = true;
    lost.map_hint_dir = -1;
    auto d = rec.step(lost);
    assert(d.phase == LineLostPhase::COAST_TRAJ);
    assert(d.chosen_dir == -1);
    assert(d.yaw < -0.25);
  }
  std::cout << "[PASS] test_history_and_map_hint_fusion\n";
}

static void test_reacquire_confirm_and_cosine_rejoin()
{
  LineLostRecovery rec;
  for (int i = 0; i < 4; ++i) {
    LineLostStepInput in;
    in.now_sec = i * 0.05;
    in.line_detected = true;
    in.near_error = 0.30;
    in.far_error = 0.40;
    in.nominal_speed_mps = 0.45;
    in.nominal_yaw_rps = -0.75;
    in.odom_valid = true;
    in.odom_total_dist_m = i * 0.02;
    rec.step(in);
  }

  // Drop line for 0.25s -> COAST_TRAJ
  LineLostStepInput lost;
  lost.now_sec = 0.20;
  lost.line_detected = false;
  lost.odom_valid = true;
  lost.odom_total_dist_m = 0.08;
  auto d_lost = rec.step(lost);
  assert(d_lost.phase == LineLostPhase::COAST_TRAJ);
  const double start_yaw = d_lost.yaw;

  // Frame 1 of reacquire: stay confirming in recovery, not immediately tracking
  LineLostStepInput re1;
  re1.now_sec = 0.30;
  re1.line_detected = true;
  re1.nominal_speed_mps = 0.55;
  re1.nominal_yaw_rps = 0.15;
  auto d_re1 = rec.step(re1);
  assert(d_re1.phase == LineLostPhase::COAST_TRAJ);
  assert(d_re1.override_control);

  // Frame 2 confirmed -> enters REJOIN_BLEND
  LineLostStepInput re2 = re1;
  re2.now_sec = 0.35;
  auto d_re2 = rec.step(re2);
  assert(d_re2.phase == LineLostPhase::REJOIN_BLEND);
  assert(d_re2.override_control);

  // Mid-blend (0.09s after rejoin_start=0.35s, blend=0.18s -> u=0.5, w=0.5)
  LineLostStepInput re_mid = re2;
  re_mid.now_sec = 0.44;
  auto d_mid = rec.step(re_mid);
  assert(d_mid.phase == LineLostPhase::REJOIN_BLEND);
  assert(d_mid.yaw > start_yaw && d_mid.yaw < re_mid.nominal_yaw_rps);

  // End of blend (0.55s >= 0.35+0.18) -> returns to TRACKING cleanly
  LineLostStepInput re_done = re2;
  re_done.now_sec = 0.55;
  auto d_done = rec.step(re_done);
  assert(d_done.phase == LineLostPhase::TRACKING);
  assert(!d_done.override_control);
  std::cout << "[PASS] test_reacquire_confirm_and_cosine_rejoin\n";
}

static void test_safety_abort_bounds_and_ntp_jump_immunity()
{
  // A) Distance bound (max_lost_dist_m = 0.70), plus single-step NTP jump guard
  {
    LineLostRecovery rec;
    LineLostStepInput tr;
    tr.now_sec = 0.0;
    tr.line_detected = true;
    tr.nominal_yaw_rps = -0.3;
    tr.odom_valid = true;
    tr.odom_total_dist_m = 1.00;
    rec.step(tr);

    // Inject huge +5.0m NTP jump on first lost step -> rejected, uses kinematic dt (~0.02m)
    LineLostStepInput l1;
    l1.now_sec = 0.05;
    l1.line_detected = false;
    l1.odom_valid = true;
    l1.odom_total_dist_m = 6.00;
    auto d1 = rec.step(l1);
    assert(d1.phase == LineLostPhase::COAST_TRAJ);
    assert(!d1.publish_stop);

    // Inject huge +5.0m NTP jump on a mid-lost tick -> rejected by ntp_jump_reject_m, uses kinematic dt
    LineLostStepInput l2;
    l2.now_sec = 0.08;
    l2.line_detected = false;
    l2.odom_valid = true;
    l2.odom_total_dist_m = 11.00;
    auto d2 = rec.step(l2);
    assert(d2.phase == LineLostPhase::COAST_TRAJ);
    assert(!d2.publish_stop);

    // Real incremental distance > 0.70m triggers SAFETY_ABORT
    double dist = 11.00;
    bool aborted = false;
    for (int k = 1; k <= 6; ++k) {
      dist += 0.16;  // under 0.50m ntp_jump_reject_m per step
      LineLostStepInput lk;
      lk.now_sec = 0.08 + k * 0.10;
      lk.line_detected = false;
      lk.odom_valid = true;
      lk.odom_total_dist_m = dist;
      auto dk = rec.step(lk);
      if (dk.phase == LineLostPhase::SAFETY_ABORT) {
        assert(dk.publish_stop && dk.speed == 0.0 && dk.yaw == 0.0);
        aborted = true;
        break;
      }
    }
    assert(aborted);
    // Remains latched even if line_detected toggles true until reset()
    LineLostStepInput latch_chk;
    latch_chk.now_sec = 1.2;
    latch_chk.line_detected = true;
    auto dl = rec.step(latch_chk);
    assert(dl.phase == LineLostPhase::SAFETY_ABORT);
    assert(dl.publish_stop);
    rec.reset();
    assert(rec.phase() == LineLostPhase::TRACKING);
  }

  // B) Yaw bound (max_lost_yaw_deg = 75)
  {
    LineLostRecovery rec;
    LineLostStepInput tr;
    tr.now_sec = 0.0;
    tr.line_detected = true;
    tr.odom_valid = true;
    tr.odom_yaw_rad = 0.0;
    rec.step(tr);

    bool aborted = false;
    for (int k = 0; k < 5; ++k) {
      LineLostStepInput l;
      l.now_sec = 0.05 + k * 0.10;
      l.line_detected = false;
      l.odom_valid = true;
      l.odom_yaw_rad = k * 0.40;  // 0, 0.4, 0.8, 1.2, 1.6 rad (~91.7 deg > 75 deg)
      auto d = rec.step(l);
      if (d.phase == LineLostPhase::SAFETY_ABORT) {
        assert(d.publish_stop);
        aborted = true;
        break;
      }
    }
    assert(aborted);
  }

  // C) Time bound (max_lost_time_sec = 2.20)
  {
    LineLostRecovery rec;
    LineLostStepInput tr;
    tr.now_sec = 10.0;
    tr.line_detected = true;
    rec.step(tr);

    bool aborted = false;
    for (int k = 1; k <= 26; ++k) {
      LineLostStepInput l;
      l.now_sec = 10.0 + k * 0.10;
      l.line_detected = false;
      l.odom_valid = false;
      auto d = rec.step(l);
      if (d.phase == LineLostPhase::SAFETY_ABORT) {
        aborted = true;
        break;
      }
    }
    assert(aborted);
  }
  std::cout << "[PASS] test_safety_abort_bounds_and_ntp_jump_immunity\n";
}

static void test_yield_to_finish_stop()
{
  LineLostRecovery rec;
  LineLostStepInput tr;
  tr.now_sec = 0.0;
  tr.line_detected = true;
  tr.nominal_speed_mps = 0.30;
  rec.step(tr);

  LineLostStepInput l;
  l.now_sec = 0.5;
  l.line_detected = false;
  l.yield_to_finish_stop = true;
  auto d = rec.step(l);
  assert(d.phase == LineLostPhase::TRACKING);
  assert(!d.override_control);
  assert(!d.publish_stop);
  std::cout << "[PASS] test_yield_to_finish_stop\n";
}

int main()
{
  test_history_and_map_hint_fusion();
  test_reacquire_confirm_and_cosine_rejoin();
  test_safety_abort_bounds_and_ntp_jump_immunity();
  test_yield_to_finish_stop();
  std::cout << "ALL 4 LINE LOST RECOVERY TESTS PASSED.\n";
  return 0;
}
