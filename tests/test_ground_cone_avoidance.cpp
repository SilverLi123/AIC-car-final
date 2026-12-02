#include <cassert>
#include <cmath>
#include <iostream>

#include "line_follower/ground_cone_avoidance.hpp"

using line_follower::GroundConeAvoidance;
using line_follower::GroundConeConfig;
using line_follower::GroundConeDecision;
using line_follower::GroundConeInput;
using line_follower::GroundConePhase;
using line_follower::GroundHomography;

namespace
{

// Invert checked_default_20261030() approximately along center u=340.5 for clean test inputs:
// X_right = (u - 340.5) / den, Y_fwd = (-0.457844*v + 429.4079) / den, den = 8.890323*v - 1607.003
void ground_to_pixel(
  const GroundHomography & gh, double x_fwd_cam_m, double y_left_m, double * out_u, double * out_v)
{
  const double a = gh.h[4];
  const double b = gh.h[5];
  const double c = gh.h[7];
  const double d = gh.h[8];
  const double v = (b - d * x_fwd_cam_m) / (c * x_fwd_cam_m - a);
  const double den = c * v + d;
  const double u = -y_left_m * den - gh.h[2];
  *out_u = u;
  *out_v = v;
}

GroundConeConfig make_ring_cfg()
{
  GroundConeConfig cfg;
  cfg.vehicle_half_width_m = 0.095;
  cfg.front_overhang_m = 0.155;
  cfg.rear_overhang_m = 0.120;
  cfg.safety_margin_m = 0.025;
  cfg.rear_clear_margin_m = 0.055;
  cfg.max_lat_accel_mps2 = 0.38;
  cfg.recovery_sec = 0.45;
  cfg.max_yaw_rate_rps = 1.45;
  cfg.max_pass_speed_mps = 0.60;
  cfg.tight_gap_speed_mps = 0.30;
  cfg.min_pass_speed_mps = 0.25;
  cfg.lock_dist_m = 0.52;
  cfg.preview_override_control = false;
  return cfg;
}

void test_preview_does_not_override_steering_and_avoids_far_flip()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundConeAvoidance gca;
  gca.set_homography(gh);
  gca.set_config(make_ring_cfg());

  // Far detection at x_cam = 0.64m (x_body = 0.795m > lock_dist + front_overhang = 0.675m)
  double u_c = 0.0, v_c = 0.0, u_l = 0.0, u_r = 0.0, v_tmp = 0.0;
  ground_to_pixel(gh, 0.64, 0.05, &u_c, &v_c);
  ground_to_pixel(gh, 0.64, 0.23, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.64, -0.24, &u_r, &v_tmp);

  GroundConeInput in;
  in.now_sec = 10.0;
  in.cone_seen = true;
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.cone_left_u = u_c - 10.0;
  in.cone_right_u = u_c + 10.0;
  in.road_edges_valid = true;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  in.road_left_bounded = true;
  in.road_right_bounded = true;
  in.odom_valid = true;
  in.odom_x_m = 1.0;
  in.odom_y_m = 0.0;
  in.odom_yaw_rad = 0.0;
  in.odom_speed_mps = 0.58;
  in.nominal_speed_mps = 0.58;
  in.nominal_yaw_rps = -0.35;
  in.line_target_valid = true;
  in.line_target_u = 340.5;

  const GroundConeDecision d1 = gca.step(in);
  assert(d1.phase == GroundConePhase::PREVIEW);
  assert(!d1.override_control);
  assert(std::abs(d1.speed - 0.58) < 1e-9);
  assert(std::abs(d1.yaw - (-0.35)) < 1e-9);

  // Move closer into lock window (x_cam = 0.45m, x_body = 0.605m) with second hit
  in.now_sec = 10.04;
  in.odom_x_m = 1.19;
  ground_to_pixel(gh, 0.45, 0.05, &u_c, &v_c);
  ground_to_pixel(gh, 0.45, 0.23, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.45, -0.24, &u_r, &v_tmp);
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.road_left_u = u_l;
  in.road_right_u = u_r;

  const GroundConeDecision d2 = gca.step(in);
  assert(d2.phase == GroundConePhase::LOCKED);
  assert(d2.override_control);
  assert(d2.side == -1);  // right gap (0.29 - r) > left gap (0.18 - r)
  std::cout << "[PASS] test_preview_does_not_override_steering_and_avoids_far_flip\n";
}

void test_rear_clear_hold_and_recovering_respect_physical_lat_accel_cap()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundConeAvoidance gca;
  GroundConeConfig cfg = make_ring_cfg();
  cfg.max_lat_accel_mps2 = 0.38;
  cfg.max_yaw_rate_rps = 1.45;
  gca.set_homography(gh);
  gca.set_config(cfg);

  double u_c = 0.0, v_c = 0.0, u_l = 0.0, u_r = 0.0, v_tmp = 0.0;
  ground_to_pixel(gh, 0.40, 0.10, &u_c, &v_c);
  ground_to_pixel(gh, 0.40, 0.24, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.40, -0.24, &u_r, &v_tmp);

  GroundConeInput in;
  in.now_sec = 1.00;
  in.cone_seen = true;
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.cone_left_u = u_c - 10.0;
  in.cone_right_u = u_c + 10.0;
  in.road_edges_valid = true;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  in.road_left_bounded = true;
  in.road_right_bounded = true;
  in.odom_valid = true;
  in.odom_speed_mps = 0.55;
  in.nominal_speed_mps = 0.55;
  in.nominal_yaw_rps = -0.20;
  in.line_target_valid = true;
  in.line_target_u = 340.5;

  const GroundConeDecision lock_d = gca.step(in);
  assert(lock_d.phase == GroundConePhase::LOCKED);
  assert(lock_d.side == -1);

  // Cone leaves FOV and enters REAR_CLEAR_HOLD while curve asks for huge -1.85 rad/s at odom_v = 0.51
  in.now_sec = 1.05;
  in.cone_seen = false;
  in.odom_x_m = 0.42;  // cone_x = 0.555 - 0.42 = 0.135m < front_overhang + 0.14
  in.odom_speed_mps = 0.51;
  in.nominal_speed_mps = 0.36;
  in.nominal_yaw_rps = -1.85;

  const GroundConeDecision hold_d = gca.step(in);
  assert(hold_d.phase == GroundConePhase::REAR_CLEAR_HOLD);
  assert(in.odom_speed_mps * std::abs(hold_d.yaw) <= 0.38 * 1.25 + 1e-6);

  // Advance until rear bumper clears (2 consecutive clear_votes required) -> RECOVERING must also obey physical lat-accel cap
  in.now_sec = 1.50;
  in.odom_x_m = 0.80;
  const GroundConeDecision clear_v1 = gca.step(in);
  assert(clear_v1.phase == GroundConePhase::REAR_CLEAR_HOLD);
  assert(in.odom_speed_mps * std::abs(clear_v1.yaw) <= 0.38 * 1.25 + 1e-6);

  in.now_sec = 1.54;
  in.odom_x_m = 0.82;
  const GroundConeDecision rec_trigger = gca.step(in);
  assert(rec_trigger.phase == GroundConePhase::RECOVERING);
  assert(in.odom_speed_mps * std::abs(rec_trigger.yaw) <= 0.38 * 1.25 + 1e-6);

  in.now_sec = 1.58;
  in.odom_x_m = 0.84;
  const GroundConeDecision rec_d = gca.step(in);
  assert(rec_d.phase == GroundConePhase::RECOVERING);
  assert(in.odom_speed_mps * std::abs(rec_d.yaw) <= 0.38 * 1.25 + 1e-6);
  std::cout << "[PASS] test_rear_clear_hold_and_recovering_respect_physical_lat_accel_cap\n";
}

void test_stale_rotated_lane_edges_are_not_carried_across_cones()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundConeAvoidance gca;
  gca.set_homography(gh);
  gca.set_config(make_ring_cfg());

  // Cone 1 on straight heading
  double u_c = 0.0, v_c = 0.0, u_l = 0.0, u_r = 0.0, v_tmp = 0.0;
  ground_to_pixel(gh, 0.40, 0.10, &u_c, &v_c);
  ground_to_pixel(gh, 0.40, 0.24, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.40, -0.24, &u_r, &v_tmp);

  GroundConeInput in;
  in.now_sec = 1.00;
  in.cone_seen = true;
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.cone_left_u = u_c - 10.0;
  in.cone_right_u = u_c + 10.0;
  in.road_edges_valid = true;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  in.road_left_bounded = true;
  in.road_right_bounded = true;
  in.odom_valid = true;
  in.odom_speed_mps = 0.50;
  in.nominal_speed_mps = 0.50;
  in.nominal_yaw_rps = 0.0;
  in.line_target_valid = true;
  in.line_target_u = 340.5;
  gca.step(in);

  // Clear Cone 1 completely
  in.now_sec = 1.40;
  in.cone_seen = false;
  in.odom_x_m = 0.85;
  gca.step(in);
  in.now_sec = 1.45;
  gca.step(in);
  in.now_sec = 2.00;  // recovery complete
  const GroundConeDecision done_d = gca.step(in);
  assert(done_d.phase == GroundConePhase::IDLE);

  // Cone 2 appears after car turned 90 deg right without bounded road_edges_valid
  in.now_sec = 3.00;
  in.odom_x_m = 1.50;
  in.odom_y_m = -0.80;
  in.odom_yaw_rad = -1.57;
  ground_to_pixel(gh, 0.42, 0.09, &u_c, &v_c);
  in.cone_seen = true;
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.road_edges_valid = false;
  in.line_target_valid = true;
  in.line_target_u = 355.0;

  const GroundConeDecision c2_d = gca.step(in);
  assert(c2_d.left_gap_m + c2_d.right_gap_m + 2.0 * c2_d.cone_r_m < 0.70);
  std::cout << "[PASS] test_stale_rotated_lane_edges_are_not_carried_across_cones\n";
}

void test_nominal_clearly_safe_preserves_high_pass_speed()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundConeAvoidance gca;
  gca.set_homography(gh);
  gca.set_config(make_ring_cfg());  // max_pass_speed_mps = 0.60

  // Cone sits cleanly at left edge (y = +0.18m) while nominal line target is at y = -0.05m
  double u_c = 0.0, v_c = 0.0, u_l = 0.0, u_r = 0.0, u_nom = 0.0, v_tmp = 0.0;
  ground_to_pixel(gh, 0.42, 0.18, &u_c, &v_c);
  ground_to_pixel(gh, 0.42, 0.25, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.42, -0.25, &u_r, &v_tmp);
  ground_to_pixel(gh, 0.42, -0.05, &u_nom, &v_tmp);

  GroundConeInput in;
  in.now_sec = 5.0;
  in.cone_seen = true;
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.cone_left_u = u_c - 6.0;
  in.cone_right_u = u_c + 6.0;
  in.road_edges_valid = true;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  in.road_left_bounded = true;
  in.road_right_bounded = true;
  in.odom_valid = true;
  in.odom_speed_mps = 0.60;
  in.nominal_speed_mps = 0.60;
  in.nominal_yaw_rps = -0.10;
  in.line_target_valid = true;
  in.line_target_u = u_nom;

  const GroundConeDecision d = gca.step(in);
  assert(d.phase == GroundConePhase::LOCKED);
  assert(d.side == -1);
  assert(d.speed >= 0.56);
  std::cout << "[PASS] test_nominal_clearly_safe_preserves_high_pass_speed\n";
}

void test_outer_left_cone_in_sharp_right_curve_preserves_right_turn_yaw()
{
  // Outer-left cone in sharp right curve: enters LOCKED cleanly under Fork's 2-hit x_cam<=0.28m rule
  // and preserves sharp right curve steering instead of driving straight.
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundConeAvoidance gca;
  gca.set_homography(gh);
  GroundConeConfig cfg = make_ring_cfg();
  cfg.max_lat_accel_mps2 = 0.58;
  cfg.safety_margin_m = 0.012;
  cfg.preview_override_control = true;
  gca.set_config(cfg);

  double u_c = 0.0, v_c = 0.0, u_l = 0.0, u_r = 0.0, v_tmp = 0.0;
  ground_to_pixel(gh, 0.26, 0.18, &u_c, &v_c);
  ground_to_pixel(gh, 0.26, 0.26, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.26, -0.25, &u_r, &v_tmp);

  GroundConeInput in;
  in.now_sec = 14.46;
  in.cone_seen = false;
  in.odom_valid = true;
  in.odom_x_m = -0.02;
  in.odom_speed_mps = 0.42;
  in.nominal_speed_mps = 0.40;
  in.nominal_yaw_rps = -1.45;
  gca.step(in);

  in.now_sec = 14.50;
  in.cone_seen = true;
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.cone_left_u = u_c - 8.0;
  in.cone_right_u = u_c + 8.0;
  in.road_edges_valid = true;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  in.road_left_bounded = true;
  in.road_right_bounded = true;
  in.odom_valid = true;
  in.odom_x_m = 0.0;
  in.odom_speed_mps = 0.42;
  in.nominal_speed_mps = 0.40;
  in.nominal_yaw_rps = -1.45;
  in.line_target_valid = true;
  in.line_target_u = 340.5 + 140.0;
  gca.step(in);

  in.now_sec = 14.54;
  in.odom_x_m = 0.015;
  const GroundConeDecision d = gca.step(in);
  assert(d.phase == GroundConePhase::LOCKED);
  assert(d.side == -1);
  assert(d.yaw <= -1.05);
  std::cout << "[PASS] test_outer_left_cone_in_sharp_right_curve_preserves_right_turn_yaw\n";
}

void test_ntp_odom_jump_and_float32_freeze_does_not_stall_rear_clear()
{
  // Reproduces V4 20000101_080126 t=7.03s -> 45s: /odom position jumped to 3.945e8 m and froze at constant ULP.
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundConeAvoidance gca;
  gca.set_homography(gh);
  GroundConeConfig cfg = make_ring_cfg();
  cfg.max_lat_accel_mps2 = 0.50;
  cfg.rear_clear_margin_m = 0.018;
  gca.set_config(cfg);

  double u_c = 0.0, v_c = 0.0, u_l = 0.0, u_r = 0.0, v_tmp = 0.0;
  ground_to_pixel(gh, 0.35, 0.10, &u_c, &v_c);
  ground_to_pixel(gh, 0.35, 0.25, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.35, -0.25, &u_r, &v_tmp);

  GroundConeInput in;
  in.now_sec = 7.0;
  in.cone_seen = true;
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.cone_left_u = u_c - 8.0;
  in.cone_right_u = u_c + 8.0;
  in.road_edges_valid = true;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  in.road_left_bounded = true;
  in.road_right_bounded = true;
  in.odom_valid = true;
  in.odom_x_m = 394544704.0;
  in.odom_y_m = 115591024.0;
  in.odom_yaw_rad = 0.0;
  in.odom_speed_mps = 0.55;
  in.nominal_speed_mps = 0.55;
  in.nominal_yaw_rps = -0.35;
  in.line_target_valid = true;
  in.line_target_u = 340.5;

  const GroundConeDecision locked = gca.step(in);
  assert(locked.phase == GroundConePhase::LOCKED);

  // Cone leaves FOV; corrupted raw /odom stays frozen at 3.945e8 while car moves at 0.55 m/s
  in.cone_seen = false;
  bool reached_recovery = false;
  double prev_x = locked.cone_x_m;
  bool x_decreased = false;
  for (int i = 1; i <= 35; ++i) {
    in.now_sec = 7.0 + i * 0.04;
    const GroundConeDecision step_d = gca.step(in);
    if (step_d.phase == GroundConePhase::RECOVERING || step_d.phase == GroundConePhase::IDLE) {
      reached_recovery = true;
      break;
    }
    if (step_d.cone_x_m < prev_x - 0.05) {
      x_decreased = true;
    }
  }
  assert(x_decreased);
  assert(reached_recovery);
  std::cout << "[PASS] test_ntp_odom_jump_and_float32_freeze_does_not_stall_rear_clear\n";
}

void test_v5_blocked_reversal_and_no_rear_hold_relock()
{
  // Part A: Reproduces V5 21.03s (x=0.37m, y=0.18m, lg=0.26m -> opp=+0.07, rg=0.13m -> cur=-0.06).
  // Car should reverse cleanly at x=0.37m without waiting until 0.27m.
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundConeAvoidance gca;
  gca.set_homography(gh);
  GroundConeConfig cfg = make_ring_cfg();
  cfg.tight_gap_speed_mps = 0.34;
  gca.set_config(cfg);

  double u_c = 0.0, v_c = 0.0, u_l = 0.0, u_r = 0.0, v_tmp = 0.0;
  // Lock initial cone on right side temporarily (right gap wider far out)
  ground_to_pixel(gh, 0.42, 0.02, &u_c, &v_c);
  ground_to_pixel(gh, 0.42, 0.18, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.42, -0.30, &u_r, &v_tmp);

  GroundConeInput in;
  in.now_sec = 20.6;
  in.cone_seen = true;
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.cone_left_u = u_c - 6.0;
  in.cone_right_u = u_c + 6.0;
  in.road_edges_valid = true;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  in.road_left_bounded = true;
  in.road_right_bounded = true;
  in.odom_valid = true;
  in.odom_x_m = 0.0;
  in.odom_y_m = 0.0;
  in.odom_yaw_rad = 0.0;
  in.odom_speed_mps = 0.42;
  in.nominal_speed_mps = 0.42;
  in.nominal_yaw_rps = 0.46;
  in.line_target_valid = true;
  in.line_target_u = 340.5 - 60.0;
  const GroundConeDecision init_lock = gca.step(in);
  assert(init_lock.phase == GroundConePhase::LOCKED && init_lock.side == -1);

  // Now road turns left ahead so at x=0.37m left_gap ~ 0.26m (+0.07) vs right_gap ~ 0.13m (-0.06):
  in.now_sec = 20.68;
  in.odom_x_m = 0.16;
  ground_to_pixel(gh, 0.21, 0.14, &u_c, &v_c);
  ground_to_pixel(gh, 0.21, 0.46, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.21, -0.05, &u_r, &v_tmp);
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  gca.step(in);
  in.now_sec = 20.72;
  const GroundConeDecision rev = gca.step(in);
  assert(rev.phase == GroundConePhase::LOCKED && rev.side == 1);

  // Part B: Reproduces V5 12.49s: once cone moves behind front bumper (x <= 0.145m),
  // a brief re-glimpse must stay in REAR_CLEAR_HOLD, not re-lock tight_gap v=0.28.
  in.now_sec = 21.10;
  in.odom_x_m = 0.50;  // cone_x ~ 0.08m (behind front bumper)
  in.cone_seen = false;
  const GroundConeDecision hold1 = gca.step(in);
  assert(hold1.phase == GroundConePhase::REAR_CLEAR_HOLD);
  in.now_sec = 21.14;
  in.cone_seen = true;
  in.cone_u = u_c;
  in.cone_v = 475.0;  // bottom-edge pixel glimpse
  const GroundConeDecision hold2 = gca.step(in);
  assert(hold2.phase == GroundConePhase::REAR_CLEAR_HOLD ||
         hold2.phase == GroundConePhase::RECOVERING);
  std::cout << "[PASS] test_v5_blocked_reversal_and_no_rear_hold_relock\n";
}

void test_v6_corner_cone_keepout_and_no_late_flip_or_stale_ghost()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundConeAvoidance gca;
  gca.set_homography(gh);
  GroundConeConfig cfg = make_ring_cfg();
  cfg.tight_gap_speed_mps = 0.30;
  gca.set_config(cfg);

  // Lock initial cone at x_cam = 0.26m (y=0.14m, y_l=0.30m, y_r=-0.18m) with 2 hits.
  double u_c = 0.0, v_c = 0.0, u_l = 0.0, u_r = 0.0, v_tmp = 0.0;
  ground_to_pixel(gh, 0.26, 0.14, &u_c, &v_c);
  ground_to_pixel(gh, 0.26, 0.30, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.26, -0.18, &u_r, &v_tmp);

  GroundConeInput in;
  in.now_sec = 18.30;
  in.cone_seen = true;
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.cone_left_u = u_c - 6.0;
  in.cone_right_u = u_c + 6.0;
  in.road_edges_valid = true;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  in.road_left_bounded = true;
  in.road_right_bounded = true;
  in.odom_valid = true;
  in.odom_x_m = 0.0;
  in.odom_y_m = 0.0;
  in.odom_yaw_rad = 0.0;
  in.odom_speed_mps = 0.40;
  in.nominal_speed_mps = 0.45;
  in.nominal_yaw_rps = 0.30;
  in.line_target_valid = true;
  in.line_target_u = 300.0;
  gca.step(in);
  in.now_sec = 18.34;
  in.odom_x_m = 0.01;
  const GroundConeDecision lock_d = gca.step(in);
  assert(lock_d.phase == GroundConePhase::LOCKED && lock_d.side == -1);

  // Close approach x_cam = 0.08m (cone_x = 0.235m <= 0.10 + 0.155 = 0.255m): must NOT flip side near bumper.
  in.now_sec = 18.70;
  in.odom_x_m = 0.17;
  ground_to_pixel(gh, 0.08, 0.05, &u_c, &v_c);
  ground_to_pixel(gh, 0.08, 0.35, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.08, -0.15, &u_r, &v_tmp);
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  const GroundConeDecision close_d = gca.step(in);
  assert(close_d.side == -1);

  // Stale ghost lock release: lock at x_cam = 0.36m, y = 0.15m (x_body = 0.515m > front_overhang + 0.16),
  // then advance now_sec += 0.20 while a closer different cone appears at x_cam = 0.20m, y = -0.15m.
  gca.reset();
  in.now_sec = 36.30;
  in.odom_x_m = 0.0;
  in.nominal_yaw_rps = 0.20;
  ground_to_pixel(gh, 0.36, 0.15, &u_c, &v_c);
  ground_to_pixel(gh, 0.36, 0.30, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.36, -0.20, &u_r, &v_tmp);
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  gca.step(in);
  in.now_sec = 36.34;
  assert(gca.step(in).phase == GroundConePhase::LOCKED);

  in.odom_x_m = 0.02;
  ground_to_pixel(gh, 0.20, -0.15, &u_c, &v_c);
  ground_to_pixel(gh, 0.20, 0.20, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.20, -0.30, &u_r, &v_tmp);
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  in.now_sec = 36.54;
  const GroundConeDecision switch_d = gca.step(in);
  assert(switch_d.cone_y_m < 0.0);
  std::cout << "[PASS] test_v6_corner_cone_keepout_and_no_late_flip_or_stale_ghost\n";
}

void test_hard_border_clamp_and_edge_taper_prevents_line_pressing()
{
  GroundConeAvoidance gca;
  gca.set_homography(GroundHomography::checked_default_20261030());

  GroundConeDecision dec{};
  for (int i = 0; i < 4; ++i) {
    GroundConeInput in;
    in.now_sec = 5.0 + 0.04 * i;
    in.cone_seen = true;
    in.cone_u = 270.0;
    in.cone_v = 330.0;
    in.cone_left_u = 250.0;
    in.cone_right_u = 290.0;
    in.road_edges_valid = true;
    in.road_left_u = 90.0;
    in.road_right_u = 550.0;
    in.road_left_bounded = true;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = 0.02 * i;
    in.odom_speed_mps = 0.40;
    in.nominal_speed_mps = 0.50;
    in.nominal_yaw_rps = 0.60;
    in.line_target_valid = true;
    in.line_target_u = 160.0;  // lane_err = -0.25 near right border when side=-1
    dec = gca.step(in);
  }
  assert(dec.override_control);
  assert(dec.side == -1);
  assert(dec.yaw > 0.35);
  std::cout << "[PASS] test_hard_border_clamp_and_edge_taper_prevents_line_pressing\n";
}

void test_rear_clear_hold_curve_edge_emergency_never_drives_off_curve()
{
  GroundConeAvoidance gca;
  gca.set_homography(GroundHomography::checked_default_20261030());

  double t = 10.0;
  double x = 0.0;
  for (int i = 0; i < 4; ++i) {
    t += 0.04;
    x += 0.40 * 0.04;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = true;
    in.cone_u = 250.0;
    in.cone_v = 350.0 + 18.0 * i;
    in.cone_left_u = 225.0;
    in.cone_right_u = 275.0;
    in.road_edges_valid = true;
    in.road_left_u = 90.0;
    in.road_right_u = 560.0;
    in.road_left_bounded = true;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = x;
    in.odom_speed_mps = 0.40;
    in.nominal_speed_mps = 0.50;
    in.nominal_yaw_rps = 0.80;
    gca.step(in);
  }

  GroundConeDecision dec{};
  for (int i = 0; i < 10; ++i) {
    t += 0.04;
    x += 0.35 * 0.04;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = false;
    in.odom_valid = true;
    in.odom_x_m = x;
    in.odom_speed_mps = 0.35;
    in.nominal_speed_mps = 0.35;
    in.nominal_yaw_rps = 2.00;
    in.line_target_valid = true;
    in.line_target_u = 115.0;
    dec = gca.step(in);
  }
  assert(dec.phase == GroundConePhase::REAR_CLEAR_HOLD);
  assert(dec.yaw >= 1.10);
  std::cout << "[PASS] test_rear_clear_hold_curve_edge_emergency_never_drives_off_curve\n";
}

void test_sharp_left_scurve_clipped_inner_edge_defers_lock()
{
  GroundConeAvoidance gca;
  gca.set_homography(GroundHomography::checked_default_20261030());

  double t = 40.0;
  {
    GroundConeInput init_in;
    init_in.now_sec = t;
    init_in.cone_seen = false;
    init_in.odom_valid = true;
    init_in.nominal_speed_mps = 0.42;
    init_in.nominal_yaw_rps = 1.50;
    gca.step(init_in);
  }
  GroundConeDecision pre{};
  for (int i = 0; i < 3; ++i) {
    t += 0.04;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = true;
    in.cone_u = 180.0;
    in.cone_v = 288.0 + 4.0 * i;
    in.cone_left_u = 165.0;
    in.cone_right_u = 195.0;
    in.road_edges_valid = true;
    in.road_left_u = 8.0;
    in.road_right_u = 520.0;
    in.road_left_bounded = false;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = 0.01 * i;
    in.odom_speed_mps = 0.40;
    in.nominal_speed_mps = 0.42;
    in.nominal_yaw_rps = 1.50;
    pre = gca.step(in);
  }
  assert(pre.phase == GroundConePhase::PREVIEW);
  assert(pre.yaw > 0.80);

  GroundConeDecision locked{};
  for (int i = 0; i < 2; ++i) {
    t += 0.04;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = true;
    in.cone_u = 420.0;
    in.cone_v = 345.0 + 10.0 * i;
    in.cone_left_u = 400.0;
    in.cone_right_u = 440.0;
    in.road_edges_valid = true;
    in.road_left_u = 80.0;
    in.road_right_u = 500.0;
    in.road_left_bounded = true;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = 0.16 + 0.012 * i;
    in.odom_y_m = 0.08 + 0.008 * i;
    in.odom_yaw_rad = 0.65 + 0.05 * i;
    in.odom_speed_mps = 0.36;
    in.nominal_speed_mps = 0.37;
    in.nominal_yaw_rps = 1.50;
    locked = gca.step(in);
  }
  assert(locked.phase == GroundConePhase::LOCKED);
  assert(locked.side == 1);
  std::cout << "[PASS] test_sharp_left_scurve_clipped_inner_edge_defers_lock\n";
}

void test_early_curve_entry_outer_cone_slows_and_never_steers_outward()
{
  GroundConeAvoidance gca;
  auto cfg = gca.config();
  cfg.max_yaw_rate_rps = 2.15;
  cfg.max_lat_accel_mps2 = 0.41;
  gca.set_config(cfg);
  gca.set_homography(GroundHomography::checked_default_20261030());

  double t = 70.0;
  {
    GroundConeInput init_in;
    init_in.now_sec = t;
    init_in.cone_seen = false;
    init_in.odom_valid = true;
    init_in.nominal_speed_mps = 0.60;
    init_in.nominal_yaw_rps = 0.45;
    gca.step(init_in);
  }
  GroundConeDecision dec{};
  for (int i = 0; i < 2; ++i) {
    t += 0.04;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = true;
    in.cone_u = 60.0;
    in.cone_v = 250.0 + 4.0 * i;
    in.cone_left_u = 42.0;
    in.cone_right_u = 78.0;
    in.road_edges_valid = true;
    in.road_left_u = 0.0;
    in.road_right_u = 270.0;
    in.road_left_bounded = false;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = 0.02 * i;
    in.odom_speed_mps = 0.55;
    in.nominal_speed_mps = 0.60;
    in.nominal_yaw_rps = 0.45;
    in.line_target_valid = true;
    in.line_target_u = 250.0;
    dec = gca.step(in);
  }
  assert(dec.phase == GroundConePhase::PREVIEW);
  assert(dec.speed <= 0.24);
  assert(dec.yaw >= 0.45);
  std::cout << "[PASS] test_early_curve_entry_outer_cone_slows_and_never_steers_outward\n";
}

void test_urgent_close_dodge_low_speed_reaches_full_steering_lock()
{
  GroundConeAvoidance gca;
  auto cfg = gca.config();
  cfg.max_yaw_rate_rps = 2.15;
  cfg.max_lat_accel_mps2 = 0.41;
  gca.set_config(cfg);
  gca.set_homography(GroundHomography::checked_default_20261030());

  double t = 80.0;
  {
    GroundConeInput init_in;
    init_in.now_sec = t;
    init_in.cone_seen = false;
    init_in.odom_valid = true;
    init_in.nominal_speed_mps = 0.37;
    init_in.nominal_yaw_rps = 0.95;
    gca.step(init_in);
  }
  GroundConeDecision dec{};
  const double us[] = {320.0, 326.0, 332.0, 338.0, 344.0};
  const double vs[] = {295.0, 315.0, 335.0, 355.0, 370.0};
  for (int i = 0; i < 5; ++i) {
    t += 0.04;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = true;
    in.cone_u = us[i];
    in.cone_v = vs[i];
    in.cone_left_u = us[i] - 24.0;
    in.cone_right_u = us[i] + 24.0;
    in.road_edges_valid = true;
    in.road_left_u = (i < 2) ? 25.0 : 0.0;
    in.road_right_u = 520.0;
    in.road_left_bounded = (i < 2);
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = 0.01 * i;
    in.odom_y_m = 0.002 * i;
    in.odom_yaw_rad = 0.04 * i;
    in.odom_speed_mps = 0.25;
    in.nominal_speed_mps = 0.37;
    in.nominal_yaw_rps = 0.95;
    dec = gca.step(in);
  }
  assert(dec.phase == GroundConePhase::LOCKED);
  assert(dec.side == 1);
  assert(dec.speed <= 0.23);
  assert(dec.yaw >= 1.95);
  std::cout << "[PASS] test_urgent_close_dodge_low_speed_reaches_full_steering_lock\n";
}

void test_rear_clear_hold_lost_line_clamps_away_yaw()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundConeAvoidance gca;
  gca.set_homography(gh);
  gca.set_config(make_ring_cfg());

  double u_c = 0.0, v_c = 0.0, u_l = 0.0, u_r = 0.0, v_tmp = 0.0;
  ground_to_pixel(gh, 0.30, 0.14, &u_c, &v_c);
  ground_to_pixel(gh, 0.30, 0.35, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.30, -0.15, &u_r, &v_tmp);

  GroundConeInput in;
  in.now_sec = 99.0;
  in.cone_seen = true;
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.cone_left_u = u_c - 10.0;
  in.cone_right_u = u_c + 10.0;
  in.road_edges_valid = true;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  in.road_left_bounded = true;
  in.road_right_bounded = true;
  in.odom_valid = true;
  in.odom_speed_mps = 0.32;
  in.nominal_speed_mps = 0.35;
  in.nominal_yaw_rps = 0.10;
  in.line_target_valid = true;
  in.line_target_u = 340.5;
  gca.step(in);
  in.now_sec = 99.04;
  in.odom_x_m = 0.02;
  const GroundConeDecision lock_d = gca.step(in);
  assert(lock_d.phase == GroundConePhase::LOCKED);
  assert(lock_d.side == -1);

  in.now_sec = 99.40;
  in.cone_seen = false;
  in.odom_x_m = 0.34;
  in.nominal_yaw_rps = -1.56;
  in.line_target_valid = false;
  const GroundConeDecision hold_d = gca.step(in);
  assert(hold_d.phase == GroundConePhase::REAR_CLEAR_HOLD);
  assert(hold_d.yaw >= -0.35 - 1e-6);
  std::cout << "[PASS] test_rear_clear_hold_lost_line_clamps_away_yaw\n";
}

void test_sharp_bend_outer_cone_locks_early_full_inward()
{
  GroundConeAvoidance gca;
  auto cfg = gca.config();
  cfg.max_yaw_rate_rps = 2.15;
  cfg.max_lat_accel_mps2 = 0.41;
  gca.set_config(cfg);
  gca.set_homography(GroundHomography::checked_default_20261030());

  double t = 90.0;
  {
    GroundConeInput init_in;
    init_in.now_sec = t;
    init_in.cone_seen = false;
    init_in.odom_valid = true;
    init_in.nominal_speed_mps = 0.30;
    init_in.nominal_yaw_rps = 1.65;
    gca.step(init_in);
  }
  GroundConeDecision dec{};
  for (int i = 0; i < 2; ++i) {
    t += 0.04;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = true;
    in.cone_u = 260.0 + 6.0 * i;
    in.cone_v = 286.0 + 4.0 * i;
    in.cone_left_u = in.cone_u - 18.0;
    in.cone_right_u = in.cone_u + 18.0;
    in.road_edges_valid = true;
    in.road_left_u = 18.0;
    in.road_right_u = 470.0;
    in.road_left_bounded = true;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = 0.01 * i;
    in.odom_y_m = 0.005 * i;
    in.odom_yaw_rad = 0.05 * i;
    in.odom_speed_mps = 0.30;
    in.nominal_speed_mps = 0.30;
    in.nominal_yaw_rps = 1.65;
    in.line_target_valid = true;
    in.line_target_u = 250.0;
    dec = gca.step(in);
  }
  assert(dec.phase == GroundConePhase::LOCKED);
  assert(dec.side == 1);
  assert(dec.speed <= 0.23);
  assert(dec.yaw >= 1.95);
  std::cout << "[PASS] test_sharp_bend_outer_cone_locks_early_full_inward\n";
}

void test_sharp_bend_clipped_outer_cone_full_preview_hug_not_attenuated()
{
  GroundConeAvoidance gca;
  auto cfg = gca.config();
  cfg.max_yaw_rate_rps = 2.15;
  cfg.max_lat_accel_mps2 = 0.41;
  gca.set_config(cfg);
  gca.set_homography(GroundHomography::checked_default_20261030());

  double t = 100.0;
  {
    GroundConeInput init_in;
    init_in.now_sec = t;
    init_in.cone_seen = false;
    init_in.odom_valid = true;
    init_in.nominal_speed_mps = 0.27;
    init_in.nominal_yaw_rps = 1.39;
    gca.step(init_in);
  }
  GroundConeDecision dec{};
  for (int i = 0; i < 2; ++i) {
    t += 0.04;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = true;
    in.cone_u = 20.0 + 4.0 * i;
    in.cone_v = 280.0 + 3.0 * i;
    in.cone_left_u = in.cone_u - 16.0;
    in.cone_right_u = in.cone_u + 16.0;
    in.road_edges_valid = true;
    in.road_left_u = 4.0;
    in.road_right_u = 220.0;
    in.road_left_bounded = false;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = 0.01 * i;
    in.odom_y_m = 0.005 * i;
    in.odom_yaw_rad = 0.05 * i;
    in.odom_speed_mps = 0.28;
    in.nominal_speed_mps = 0.27;
    in.nominal_yaw_rps = 1.39;
    in.line_target_valid = true;
    in.line_target_u = 200.0;
    dec = gca.step(in);
  }
  assert(dec.phase == GroundConePhase::PREVIEW);
  assert(dec.speed <= 0.23);
  assert(dec.yaw >= 1.90);
  std::cout << "[PASS] test_sharp_bend_clipped_outer_cone_full_preview_hug_not_attenuated\n";
}

void test_bottom_clipped_close_cone_does_not_drag_forward()
{
  // Reproduces V4 26.55s / 57.75s: once the cone hits bottom FOV (v >= height - 2),
  // pixel_to_ground() clamps x_cam (~0.0788m / x_body ~0.23m). Odom must still advance
  // the cone backward into REAR_CLEAR_HOLD instead of dragging it in LOCKED for 0.5s+.
  GroundConeAvoidance gca;
  auto cfg = gca.config();
  cfg.max_yaw_rate_rps = 2.15;
  cfg.max_lat_accel_mps2 = 0.41;
  gca.set_config(cfg);
  const auto hom = GroundHomography::checked_default_20261030();
  gca.set_homography(hom);

  double t = 200.0;
  double odom_x = 0.0;
  // Approach from x_body ~0.40m down to bottom clip, then continue moving forward 0.30m/s.
  GroundConeDecision dec{};
  for (int i = 0; i < 20; ++i) {
    t += 0.033;
    odom_x += 0.30 * 0.033;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = true;
    in.cone_u = 330.0;
    in.cone_v = std::min(static_cast<double>(hom.height), 350.0 + 18.0 * i);
    in.cone_left_u = 305.0;
    in.cone_right_u = 355.0;
    in.road_edges_valid = true;
    in.road_left_u = 40.0;
    in.road_right_u = 520.0;
    in.road_left_bounded = true;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = odom_x;
    in.odom_y_m = 0.0;
    in.odom_yaw_rad = 0.0;
    in.odom_speed_mps = 0.30;
    in.nominal_speed_mps = 0.50;
    in.nominal_yaw_rps = 0.0;
    dec = gca.step(in);
    if (dec.phase == GroundConePhase::REAR_CLEAR_HOLD) {
      break;
    }
  }
  assert(dec.phase == GroundConePhase::REAR_CLEAR_HOLD);
  std::cout << "[PASS] test_bottom_clipped_close_cone_does_not_drag_forward\n";
}

void test_preview_negative_margin_flips_immediately_when_opposite_wider()
{
  // Reproduces V4 50.81s / S068 Lap2: when current preview side has margin < 0 (cur_g < car_w)
  // and opposite side is meaningfully wider (> cur_g + 0.02), PREVIEW flips immediately
  // instead of waiting for +0.08m hysteresis while approaching the cone.
  GroundConeAvoidance gca;
  auto cfg = gca.config();
  cfg.vehicle_half_width_m = 0.095;
  gca.set_config(cfg);
  gca.set_homography(GroundHomography::checked_default_20261030());

  // First frame picks side=-1 (right_gap > left_gap + 0.04) with cone near center-left.
  GroundConeInput in1;
  in1.now_sec = 300.0;
  in1.cone_seen = true;
  in1.cone_u = 280.0;
  in1.cone_v = 242.0;
  in1.cone_left_u = 266.0;
  in1.cone_right_u = 294.0;
  in1.road_edges_valid = true;
  in1.road_left_u = 180.0;
  in1.road_right_u = 430.0;
  in1.road_left_bounded = true;
  in1.road_right_bounded = true;
  in1.odom_valid = true;
  in1.nominal_speed_mps = 0.45;
  in1.nominal_yaw_rps = 0.0;
  const GroundConeDecision d1 = gca.step(in1);
  assert(d1.phase == GroundConePhase::PREVIEW);
  const int initial_side = d1.side;
  assert(initial_side != 0);

  // Next frame: road narrows on chosen side so cur_g < 0.19 while opposite has ~0.05m more room.
  GroundConeInput in2 = in1;
  in2.now_sec = 300.04;
  in2.odom_x_m = 0.02;
  in2.cone_u = 280.0;
  in2.cone_v = 248.0;
  in2.cone_left_u = 266.0;
  in2.cone_right_u = 294.0;
  if (initial_side < 0) {
    in2.road_left_u = 140.0;
    in2.road_right_u = 370.0;
  } else {
    in2.road_left_u = 190.0;
    in2.road_right_u = 420.0;
  }
  const GroundConeDecision d2 = gca.step(in2);
  assert(d2.phase == GroundConePhase::PREVIEW);
  assert(d2.side == -initial_side);
  std::cout << "[PASS] test_preview_negative_margin_flips_immediately_when_opposite_wider\n";
}

void test_sharp_curve_clipped_inner_outer_cone_picks_inward_preview()
{
  // Reproduces V4 25.65s / 56.78s sharp left S-bend entry: when inner curve edge is clipped
  // and nominal_yaw_rps >= 0.85, PREVIEW should initialize inward (+1) rather than outward (-1)
  // even when the cone's single-edge synthetic left_gap looks small.
  GroundConeAvoidance gca;
  auto cfg = gca.config();
  cfg.max_yaw_rate_rps = 2.15;
  gca.set_config(cfg);
  gca.set_homography(GroundHomography::checked_default_20261030());

  GroundConeInput in;
  in.now_sec = 400.0;
  in.cone_seen = true;
  in.cone_u = 120.0;
  in.cone_v = 275.0;
  in.cone_left_u = 104.0;
  in.cone_right_u = 136.0;
  in.road_edges_valid = true;
  in.road_left_u = 4.0;
  in.road_right_u = 420.0;
  in.road_left_bounded = false;
  in.road_right_bounded = true;
  in.odom_valid = true;
  in.nominal_speed_mps = 0.37;
  in.nominal_yaw_rps = 1.50;
  in.line_target_valid = true;
  in.line_target_u = 180.0;
  const GroundConeDecision dec = gca.step(in);
  assert(dec.phase == GroundConePhase::PREVIEW);
  assert(dec.side == 1);
  std::cout << "[PASS] test_sharp_curve_clipped_inner_outer_cone_picks_inward_preview\n";
}

void test_sharp_left_bend_clipped_inner_never_locks_outer_into_cone()
{
  GroundConeAvoidance gca;
  auto cfg = gca.config();
  cfg.max_yaw_rate_rps = 1.25;
  cfg.max_lat_accel_mps2 = 0.28;
  cfg.safety_margin_m = 0.004;
  cfg.recovery_sec = 0.15;
  cfg.rear_clear_margin_m = 0.010;
  gca.set_config(cfg);
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  gca.set_homography(gh);

  double t = 500.0;
  {
    GroundConeInput init_in;
    init_in.now_sec = t;
    init_in.cone_seen = false;
    init_in.odom_valid = true;
    init_in.odom_x_m = 0.0;
    init_in.odom_speed_mps = 0.23;
    init_in.nominal_speed_mps = 0.23;
    init_in.nominal_yaw_rps = 0.72;
    gca.step(init_in);
  }

  const double odom_xs[] = {0.00, 0.05, 0.10, 0.15, 0.195};
  GroundConeDecision pre{};
  GroundConeDecision locked{};
  for (int i = 0; i < 5; ++i) {
    t += 0.04;
    const double x_cam = 0.41 - odom_xs[i];
    double u_c = 0.0, v_c = 0.0, u_nom = 0.0, v_tmp = 0.0;
    ground_to_pixel(gh, x_cam, 0.08, &u_c, &v_c);
    ground_to_pixel(gh, x_cam, 0.06, &u_nom, &v_tmp);

    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = true;
    in.cone_u = u_c;
    in.cone_v = v_c;
    in.cone_left_u = u_c - 16.0;
    in.cone_right_u = u_c + 16.0;
    in.road_edges_valid = true;
    in.road_left_u = 4.0;
    in.road_right_u = 635.0;
    in.road_left_bounded = false;
    in.road_right_bounded = false;
    in.odom_valid = true;
    in.odom_x_m = odom_xs[i];
    in.odom_speed_mps = 0.23;
    in.nominal_speed_mps = 0.23;
    in.nominal_yaw_rps = 0.72 + 0.045 * i;
    in.line_target_valid = true;
    in.line_target_u = u_nom;

    const GroundConeDecision d = gca.step(in);
    if (i < 4) {
      pre = d;
      assert(pre.phase == GroundConePhase::PREVIEW);
      assert(pre.side == 1);
    } else {
      locked = d;
    }
  }
  assert(locked.phase == GroundConePhase::LOCKED);
  assert(locked.side == 1);
  assert(locked.yaw > 0.0);
  std::cout << "[PASS] test_sharp_left_bend_clipped_inner_never_locks_outer_into_cone\n";
}

void test_rear_clear_hold_does_not_surge_speed_into_exit_curve()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  double u_c = 0.0, v_c = 0.0, u_l = 0.0, u_r = 0.0, v_tmp = 0.0;
  ground_to_pixel(gh, 0.40, 0.03, &u_c, &v_c);
  ground_to_pixel(gh, 0.40, 0.25, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.40, -0.25, &u_r, &v_tmp);

  // (a) Slow dodge entry (0.29 m/s) followed by high nominal straight speed (0.54 m/s) stays capped <= 0.35 m/s
  {
    GroundConeAvoidance gca;
    gca.set_homography(gh);
    gca.set_config(make_ring_cfg());

    GroundConeInput in;
    in.now_sec = 600.0;
    in.cone_seen = true;
    in.cone_u = u_c;
    in.cone_v = v_c;
    in.cone_left_u = u_c - 10.0;
    in.cone_right_u = u_c + 10.0;
    in.road_edges_valid = true;
    in.road_left_u = u_l;
    in.road_right_u = u_r;
    in.road_left_bounded = true;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = 0.0;
    in.odom_speed_mps = 0.40;
    in.nominal_speed_mps = 0.50;
    in.nominal_yaw_rps = -0.30;
    in.line_target_valid = true;
    in.line_target_u = 340.5;
    gca.step(in);
    in.now_sec = 600.04;
    const GroundConeDecision lock_d = gca.step(in);
    assert(lock_d.phase == GroundConePhase::LOCKED);
    assert(lock_d.side == -1);

    in.now_sec = 600.08;
    in.cone_seen = false;
    in.odom_x_m = 0.42;
    in.odom_speed_mps = 0.29;
    in.nominal_speed_mps = 0.54;
    in.nominal_yaw_rps = -0.25;
    const GroundConeDecision hold_d = gca.step(in);
    assert(hold_d.phase == GroundConePhase::REAR_CLEAR_HOLD);
    assert(hold_d.speed <= 0.35 + 1e-9);
  }

  // (b) Ring S060 straightaway entry at 0.55 m/s preserves >= 0.54 m/s pass speed
  {
    GroundConeAvoidance gca;
    gca.set_homography(gh);
    gca.set_config(make_ring_cfg());

    GroundConeInput in;
    in.now_sec = 700.0;
    in.cone_seen = true;
    in.cone_u = u_c;
    in.cone_v = v_c;
    in.cone_left_u = u_c - 10.0;
    in.cone_right_u = u_c + 10.0;
    in.road_edges_valid = true;
    in.road_left_u = u_l;
    in.road_right_u = u_r;
    in.road_left_bounded = true;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = 0.0;
    in.odom_speed_mps = 0.55;
    in.nominal_speed_mps = 0.58;
    in.nominal_yaw_rps = -0.15;
    in.line_target_valid = true;
    in.line_target_u = 340.5;
    gca.step(in);
    in.now_sec = 700.04;
    const GroundConeDecision lock_d = gca.step(in);
    assert(lock_d.phase == GroundConePhase::LOCKED);

    in.now_sec = 700.08;
    in.cone_seen = false;
    in.odom_x_m = 0.42;
    in.odom_speed_mps = 0.55;
    in.nominal_speed_mps = 0.58;
    in.nominal_yaw_rps = -0.15;
    const GroundConeDecision hold_d = gca.step(in);
    assert(hold_d.phase == GroundConePhase::REAR_CLEAR_HOLD);
    assert(hold_d.speed >= 0.54 - 1e-9);
  }

  std::cout << "[PASS] test_rear_clear_hold_does_not_surge_speed_into_exit_curve\n";
}

}  // namespace

int main()
{
  test_preview_does_not_override_steering_and_avoids_far_flip();
  test_rear_clear_hold_and_recovering_respect_physical_lat_accel_cap();
  test_stale_rotated_lane_edges_are_not_carried_across_cones();
  test_nominal_clearly_safe_preserves_high_pass_speed();
  test_outer_left_cone_in_sharp_right_curve_preserves_right_turn_yaw();
  test_ntp_odom_jump_and_float32_freeze_does_not_stall_rear_clear();
  test_v5_blocked_reversal_and_no_rear_hold_relock();
  test_v6_corner_cone_keepout_and_no_late_flip_or_stale_ghost();
  test_hard_border_clamp_and_edge_taper_prevents_line_pressing();
  test_rear_clear_hold_curve_edge_emergency_never_drives_off_curve();
  test_sharp_left_scurve_clipped_inner_edge_defers_lock();
  test_early_curve_entry_outer_cone_slows_and_never_steers_outward();
  test_urgent_close_dodge_low_speed_reaches_full_steering_lock();
  test_rear_clear_hold_lost_line_clamps_away_yaw();
  test_sharp_bend_outer_cone_locks_early_full_inward();
  test_sharp_bend_clipped_outer_cone_full_preview_hug_not_attenuated();
  test_bottom_clipped_close_cone_does_not_drag_forward();
  test_preview_negative_margin_flips_immediately_when_opposite_wider();
  test_sharp_curve_clipped_inner_outer_cone_picks_inward_preview();
  test_sharp_left_bend_clipped_inner_never_locks_outer_into_cone();
  test_rear_clear_hold_does_not_surge_speed_into_exit_curve();
  std::cout << "ALL 21 GROUND CONE AVOIDANCE TESTS PASSED.\n";
  return 0;
}
