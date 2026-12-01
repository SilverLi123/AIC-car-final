#include "line_follower/dynamic_speed_planner.hpp"
#include "line_follower/finish_stop_controller.hpp"
#include "line_follower/fork_map_memory.hpp"
#include "line_follower/line_lost_recovery.hpp"
#include "line_follower/ring_map_memory.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

using namespace line_follower;

static void test_ring_four_modules_end_to_end()
{
  RingMapMemory ring_map;
  DynamicSpeedPlanner speed_planner;
  LineLostRecovery lost_rec;
  FinishStopController finish_ctrl;

  GroundHomography gh = GroundHomography::checked_default_20261030();
  finish_ctrl.set_homography(gh);

  // Pick a valid pixel near the center-upper ROI that projects ~0.45-0.85m ahead.
  double test_v = 300.0;
  for (int pv = 260; pv <= 380; pv += 10) {
    double gx = 0.0, gy = 0.0;
    if (gh.pixel_to_ground(320.0, static_cast<double>(pv), &gx, &gy) && gx >= 0.45 && gx <= 0.85) {
      test_v = static_cast<double>(pv);
      break;
    }
  }

  double t = 0.0;
  double s = 0.0;
  double yaw = 0.0;
  int yellow_count = 0;
  bool y1 = false, y2 = false, y3 = false;
  bool saw_cruise_peak = false;
  bool saw_lost_coast = false;
  bool saw_rejoin = false;
  bool saw_armed = false;
  bool saw_locked = false;
  bool saw_braking = false;
  bool saw_settled = false;

  // Walk from 0.0m to 10.6m in 0.05s steps
  for (int step = 0; step < 600; ++step) {
    t = step * 0.05;
    if (s >= 0.25 && !y1) { y1 = true; yellow_count = 1; ring_map.on_yellow_line(yellow_count, s); }
    if (s >= 2.66 && !y2) { y2 = true; yellow_count = 2; ring_map.on_yellow_line(yellow_count, s); }
    if (s >= 6.09 && !y3) { y3 = true; yellow_count = 3; ring_map.on_yellow_line(yellow_count, s); }

    // Realistic curve profile along Ring lap
    double near_err = 0.02;
    double far_err = 0.02;
    if ((s >= 0.90 && s <= 2.25) || (s >= 4.20 && s <= 5.90) || (s >= 6.70 && s <= 8.70)) {
      near_err = -0.32;
      far_err = -0.44;
      yaw -= 0.05;
    }
    const bool dropout = (s >= 3.30 && s < 3.60);

    TrackMapInput mi;
    mi.total_dist_m = s;
    mi.unwrapped_yaw_rad = yaw;
    mi.linear_speed_mps = finish_ctrl.state() == FinishStopState::BRAKING ? 0.15 : 0.55;
    mi.angular_z_rps = -2.0 * near_err;
    mi.line_lost = dropout;
    const TrackMapSnapshot snap = ring_map.update(mi);

    DynamicSpeedInput sp_in;
    sp_in.now_sec = t;
    sp_in.base_target_speed_mps = 0.62;
    sp_in.near_error = near_err;
    sp_in.far_error = far_err;
    sp_in.yaw_cmd_rps = -2.2 * near_err;
    sp_in.map_valid = (snap.map_type != TrackMapType::NONE);
    sp_in.map_speed_ratio = snap.pre_slowdown_target_speed_ratio;
    sp_in.dist_to_next_landmark_m = snap.dist_to_next_landmark_m;
    sp_in.next_landmark_target_speed_mps = snap.next_landmark_target_speed_mps;
    sp_in.finish_zone_likelihood = snap.finish_zone_likelihood;
    sp_in.dist_to_finish_m = snap.dist_to_finish_m;
    const DynamicSpeedDecision sp_dec = speed_planner.step(sp_in);
    if (sp_dec.speed_mps >= 0.68) saw_cruise_peak = true;

    double v_cmd = sp_dec.speed_mps;
    double w_cmd = -2.2 * near_err;

    FinishStopInput fs_in;
    fs_in.now_sec = t;
    fs_in.yellow_count = yellow_count;
    fs_in.finish_zone_likelihood = snap.finish_zone_likelihood;
    fs_in.dist_to_finish_hint_m = snap.dist_to_finish_m;
    fs_in.odom_valid = true;
    fs_in.odom_x_m = s;
    fs_in.odom_y_m = 0.0;
    fs_in.odom_yaw_rad = 0.0;
    if (finish_ctrl.state() == FinishStopState::BRAKING) {
      fs_in.odom_speed_mps = 0.0;
      fs_in.odom_yaw_rate_rps = 0.0;
    } else if (finish_ctrl.state() == FinishStopState::SETTLED) {
      fs_in.odom_speed_mps = 0.0;
      fs_in.odom_yaw_rate_rps = 0.0;
    } else {
      fs_in.odom_speed_mps = v_cmd;
      fs_in.odom_yaw_rate_rps = w_cmd;
    }
    fs_in.nominal_speed_mps = v_cmd;
    fs_in.nominal_yaw_rps = w_cmd;

    if (snap.finish_zone_likelihood >= 0.45 && s >= 9.65 && s <= 9.85) {
      fs_in.obs.valid = true;
      fs_in.obs.bar_u = 320.0;
      fs_in.obs.bar_v = test_v;
      fs_in.obs.bar_angle_rad = 22.0 * 3.141592653589793 / 180.0;
      fs_in.obs.black_bar_cov = 0.78;
      fs_in.obs.end_blue_ratio = 0.75;
      fs_in.obs.white_blobs = 3;
      fs_in.obs.transitions = 8;
    }

    const FinishStopDecision fs_dec = finish_ctrl.step(fs_in);
    if (fs_dec.state == FinishStopState::ARMED) saw_armed = true;
    if (fs_dec.state == FinishStopState::END_LOCKED) saw_locked = true;
    if (fs_dec.state == FinishStopState::BRAKING) saw_braking = true;
    if (fs_dec.state == FinishStopState::SETTLED) saw_settled = true;

    if (fs_dec.override_control) {
      v_cmd = fs_dec.speed;
      w_cmd = fs_dec.yaw;
    }

    LineLostStepInput ll_in;
    ll_in.now_sec = t;
    ll_in.line_detected = !dropout;
    ll_in.near_error = near_err;
    ll_in.far_error = far_err;
    ll_in.nominal_speed_mps = v_cmd;
    ll_in.nominal_yaw_rps = w_cmd;
    ll_in.odom_valid = true;
    ll_in.odom_total_dist_m = s;
    ll_in.odom_yaw_rad = yaw;
    ll_in.map_hint_dir = snap.lost_line_recovery_hint_dir;
    ll_in.map_hint_valid = true;
    ll_in.yield_to_finish_stop =
      (fs_dec.state == FinishStopState::END_LOCKED ||
       fs_dec.state == FinishStopState::BRAKING ||
       fs_dec.state == FinishStopState::SETTLED);
    const LineLostDecision ll_dec = lost_rec.step(ll_in);
    if (ll_dec.phase == LineLostPhase::COAST_TRAJ) saw_lost_coast = true;
    if (ll_dec.phase == LineLostPhase::REJOIN_BLEND) saw_rejoin = true;
    assert(ll_dec.phase != LineLostPhase::SAFETY_ABORT);

    if (fs_dec.permanent_stopped) break;
    s += std::max(0.0, v_cmd) * 0.05;
  }

  assert(saw_cruise_peak);
  assert(saw_lost_coast);
  assert(saw_rejoin);
  assert(saw_armed);
  assert(saw_locked);
  assert(saw_braking);
  assert(saw_settled);
  std::cout << "[PASS] test_ring_four_modules_end_to_end\n";
}

static void test_fork_yield_on_end_lock_and_settle()
{
  ForkMapMemory fork_map;
  DynamicSpeedPlanner speed_planner;
  LineLostRecovery lost_rec;
  FinishStopController finish_ctrl;

  GroundHomography gh = GroundHomography::checked_default_20261030();
  finish_ctrl.set_homography(gh);

  double test_v = 300.0;
  for (int pv = 260; pv <= 380; pv += 10) {
    double gx = 0.0, gy = 0.0;
    if (gh.pixel_to_ground(320.0, static_cast<double>(pv), &gx, &gy) && gx >= 0.45 && gx <= 0.85) {
      test_v = static_cast<double>(pv);
      break;
    }
  }

  fork_map.reset_lap(0.0, 0.0, true);
  fork_map.on_yellow_line(1, 0.30);
  fork_map.on_yellow_line(2, 2.20);
  fork_map.on_yellow_line(3, 6.20);

  double s = 6.30;
  bool settled = false;
  bool yielded_during_lost = false;
  for (int k = 0; k < 200; ++k) {
    const double t = k * 0.05;
    ForkMapInput fmi;
    fmi.total_dist_m = s;
    fmi.unwrapped_yaw_rad = -1.5;
    fmi.linear_speed_mps = (finish_ctrl.state() == FinishStopState::BRAKING) ? 0.0 : 0.40;
    const TrackMapSnapshot snap = to_track_snapshot(fork_map.update(fmi));

    DynamicSpeedInput sp_in;
    sp_in.now_sec = t;
    sp_in.base_target_speed_mps = 0.60;
    sp_in.map_valid = true;
    sp_in.map_speed_ratio = snap.pre_slowdown_target_speed_ratio;
    sp_in.dist_to_next_landmark_m = snap.dist_to_next_landmark_m;
    sp_in.next_landmark_target_speed_mps = snap.next_landmark_target_speed_mps;
    sp_in.finish_zone_likelihood = snap.finish_zone_likelihood;
    sp_in.dist_to_finish_m = snap.dist_to_finish_m;
    const auto sp_dec = speed_planner.step(sp_in);

    FinishStopInput fs_in;
    fs_in.now_sec = t;
    fs_in.yellow_count = 3;
    fs_in.finish_zone_likelihood = std::max(0.55, snap.finish_zone_likelihood);
    fs_in.dist_to_finish_hint_m = snap.dist_to_finish_m;
    fs_in.odom_valid = true;
    fs_in.odom_x_m = s;
    fs_in.odom_speed_mps = (finish_ctrl.state() == FinishStopState::BRAKING ||
                            finish_ctrl.state() == FinishStopState::SETTLED) ? 0.0 : sp_dec.speed_mps;
    fs_in.nominal_speed_mps = sp_dec.speed_mps;
    if (k >= 2 && k <= 6) {
      fs_in.obs.valid = true;
      fs_in.obs.bar_u = 320.0;
      fs_in.obs.bar_v = test_v;
      fs_in.obs.bar_angle_rad = -0.25;
      fs_in.obs.black_bar_cov = 0.72;
      fs_in.obs.end_blue_ratio = 0.74;
      fs_in.obs.white_blobs = 3;
      fs_in.obs.transitions = 7;
    }
    const auto fs_dec = finish_ctrl.step(fs_in);

    // Simulate line dropout after END_LOCKED
    const bool line_ok = (k < 4);
    LineLostStepInput ll_in;
    ll_in.now_sec = t;
    ll_in.line_detected = line_ok;
    ll_in.nominal_speed_mps = fs_dec.override_control ? fs_dec.speed : sp_dec.speed_mps;
    ll_in.nominal_yaw_rps = fs_dec.override_control ? fs_dec.yaw : 0.0;
    ll_in.odom_valid = true;
    ll_in.odom_total_dist_m = s;
    ll_in.yield_to_finish_stop =
      (fs_dec.state == FinishStopState::END_LOCKED ||
       fs_dec.state == FinishStopState::BRAKING ||
       fs_dec.state == FinishStopState::SETTLED);
    const auto ll_dec = lost_rec.step(ll_in);
    if (!line_ok && ll_in.yield_to_finish_stop && !ll_dec.override_control) {
      yielded_during_lost = true;
    }
    if (fs_dec.permanent_stopped) {
      settled = true;
      break;
    }
    s += std::max(0.0, fs_dec.override_control ? fs_dec.speed : sp_dec.speed_mps) * 0.05;
  }
  assert(yielded_during_lost);
  assert(settled);
  std::cout << "[PASS] test_fork_yield_on_end_lock_and_settle\n";
}

int main()
{
  test_ring_four_modules_end_to_end();
  test_fork_yield_on_end_lock_and_settle();
  std::cout << "ALL 2 FOUR-MODULE INTEGRATION TESTS PASSED.\n";
  return 0;
}
