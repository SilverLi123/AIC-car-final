#include <cassert>
#include <cmath>
#include <iostream>

#include "line_follower/finish_stop_controller.hpp"

using line_follower::FinishEndObservation;
using line_follower::FinishStopConfig;
using line_follower::FinishStopController;
using line_follower::FinishStopDecision;
using line_follower::FinishStopInput;
using line_follower::FinishStopState;
using line_follower::GroundHomography;

namespace
{

void ground_to_pixel_center(const GroundHomography & gh, double x_cam_m, double * out_u, double * out_v)
{
  const double v = (gh.h[5] - gh.h[8] * x_cam_m) / (gh.h[7] * x_cam_m - gh.h[4]);
  *out_u = -gh.h[2];
  *out_v = v;
}

void test_early_end_lock_odom_predicted_brake_and_settle()
{
  FinishStopController fsc;
  fsc.set_homography(GroundHomography::checked_default_20261030());

  FinishStopInput in;
  in.now_sec = 10.0;
  in.odom_valid = true;
  in.odom_x_m = 0.0;
  in.odom_yaw_rad = 0.0;
  in.odom_speed_mps = 0.50;
  in.nominal_speed_mps = 0.50;
  in.nominal_yaw_rps = 0.0;

  // Mid-track false END should be ignored while IDLE
  in.finish_zone_likelihood = 0.0;
  in.obs.valid = true;
  in.obs.bar_u = 340.5;
  in.obs.bar_v = 260.0;
  auto dec = fsc.step(in);
  assert(dec.state == FinishStopState::IDLE);
  assert(!dec.override_control);

  // Enter finish zone -> ARMED -> END_LOCKED after 2 sightings at x_cam=0.50m
  double u = 0.0, v = 0.0;
  ground_to_pixel_center(fsc.homography(), 0.50, &u, &v);
  in.finish_zone_likelihood = 0.55;
  in.obs.bar_u = u;
  in.obs.bar_v = v;
  in.now_sec = 10.04;
  in.odom_x_m = 0.02;
  dec = fsc.step(in);
  assert(dec.state == FinishStopState::ARMED);

  in.now_sec = 10.08;
  in.odom_x_m = 0.04;
  ground_to_pixel_center(fsc.homography(), 0.48, &u, &v);
  in.obs.bar_u = u;
  in.obs.bar_v = v;
  dec = fsc.step(in);
  assert(dec.state == FinishStopState::END_LOCKED);
  assert(dec.override_control);
  assert(dec.speed <= 0.35);

  // Advance forward even after END leaves camera FOV (obs.valid=false) -> predicted distance triggers BRAKING!
  bool saw_braking = false;
  for (int i = 1; i <= 25; ++i) {
    in.now_sec = 10.08 + 0.04 * i;
    in.odom_x_m = 0.04 + 0.015 * i;
    in.odom_speed_mps = saw_braking ? std::max(0.0, 0.34 - 0.14 * i) : 0.34;
    in.obs.valid = false;
    dec = fsc.step(in);
    if (dec.state == FinishStopState::BRAKING) {
      saw_braking = true;
      break;
    }
  }
  assert(saw_braking);

  // Hold zero velocity for >= 0.25s -> SETTLED
  in.odom_speed_mps = 0.01;
  in.odom_yaw_rate_rps = 0.02;
  for (int i = 1; i <= 10; ++i) {
    in.now_sec += 0.04;
    dec = fsc.step(in);
  }
  assert(dec.state == FinishStopState::SETTLED);
  assert(dec.permanent_stopped);
  assert(dec.publish_stop);
  assert(dec.speed == 0.0);
  std::cout << "[PASS] test_early_end_lock_odom_predicted_brake_and_settle\n";
}

void test_angled_entry_heading_alignment_and_yellow_fallback()
{
  FinishStopController fsc;
  fsc.set_homography(GroundHomography::checked_default_20261030());

  FinishStopInput in;
  in.now_sec = 20.0;
  in.odom_valid = true;
  in.finish_zone_likelihood = 0.70;
  in.odom_speed_mps = 0.32;
  in.nominal_speed_mps = 0.32;
  in.nominal_yaw_rps = 0.0;
  double u = 0.0, v = 0.0;
  ground_to_pixel_center(fsc.homography(), 0.55, &u, &v);
  in.obs.valid = true;
  in.obs.bar_u = u;
  in.obs.bar_v = v;
  // Positive bar_angle_rad (+0.35 rad ~ +20 deg) => robot angled left => expect negative yaw correction
  in.obs.bar_angle_rad = 0.35;

  fsc.step(in);
  in.now_sec += 0.04;
  in.odom_x_m += 0.01;
  auto dec = fsc.step(in);
  assert(dec.state == FinishStopState::END_LOCKED);
  assert(dec.yaw < -0.15);

  // Fallback yellow trigger even when far from d_brake -> BRAKING immediately
  in.now_sec += 0.04;
  in.yellow_line_detected = true;
  dec = fsc.step(in);
  assert(dec.state == FinishStopState::BRAKING);
  std::cout << "[PASS] test_angled_entry_heading_alignment_and_yellow_fallback\n";
}

void test_ntp_odom_jump_immunity_and_reset()
{
  FinishStopController fsc;
  fsc.set_homography(GroundHomography::checked_default_20261030());

  FinishStopInput in;
  in.now_sec = 30.0;
  in.odom_valid = true;
  in.finish_zone_likelihood = 0.80;
  in.odom_speed_mps = 0.30;
  in.nominal_speed_mps = 0.30;
  double u = 0.0, v = 0.0;
  ground_to_pixel_center(fsc.homography(), 0.55, &u, &v);
  in.obs.valid = true;
  in.obs.bar_u = u;
  in.obs.bar_v = v;

  fsc.step(in);
  in.now_sec += 0.04;
  auto dec = fsc.step(in);
  assert(dec.state == FinishStopState::END_LOCKED);
  const double d_before = dec.predicted_dist_to_end_m;

  // Inject +5.0m NTP odom jump -> rejected, remaining distance must NOT drop to -4.5m!
  in.now_sec += 0.04;
  in.odom_x_m = 5.0;
  in.obs.valid = false;
  dec = fsc.step(in);
  assert(dec.state == FinishStopState::END_LOCKED);
  assert(std::abs(dec.predicted_dist_to_end_m - d_before) < 0.05);

  fsc.reset();
  assert(fsc.state() == FinishStopState::IDLE);
  std::cout << "[PASS] test_ntp_odom_jump_immunity_and_reset\n";
}

void test_y2_false_arm_and_single_frame_glitch_rejected()
{
  FinishStopController fsc;
  fsc.set_homography(GroundHomography::checked_default_20261030());

  FinishStopInput in;
  in.now_sec = 40.0;
  in.odom_valid = true;
  in.odom_speed_mps = 0.45;
  in.nominal_speed_mps = 0.45;
  double u = 0.0, v = 0.0;
  ground_to_pixel_center(fsc.homography(), 0.40, &u, &v);
  in.obs.valid = true;
  in.obs.bar_u = u;
  in.obs.bar_v = v;

  // Case A: Yellow line #2 (yellow_count=2 < arm_min_yellow_count=3) with low map finish likelihood
  // must stay IDLE even if obs.valid flashes true on blue-bordered digits.
  in.yellow_count = 2;
  in.yellow_line_detected = true;
  in.finish_zone_likelihood = 0.0;
  auto dec = fsc.step(in);
  assert(dec.state == FinishStopState::IDLE);
  assert(!dec.override_control);

  // Case B: While ARMED in finish zone, a single-frame obs.valid + yellow_line_detected
  // must NOT jump directly to BRAKING (requires >= lock_confirm_frames=2).
  in.now_sec = 40.04;
  in.yellow_count = 3;
  in.finish_zone_likelihood = 0.50;
  dec = fsc.step(in);
  assert(dec.state == FinishStopState::ARMED);
  assert(!dec.permanent_stopped);
  std::cout << "[PASS] test_y2_false_arm_and_single_frame_glitch_rejected\n";
}

}  // namespace

int main()
{
  test_early_end_lock_odom_predicted_brake_and_settle();
  test_angled_entry_heading_alignment_and_yellow_fallback();
  test_ntp_odom_jump_immunity_and_reset();
  test_y2_false_arm_and_single_frame_glitch_rejected();
  std::cout << "ALL 4 FINISH STOP CONTROLLER TESTS PASSED.\n";
  return 0;
}
