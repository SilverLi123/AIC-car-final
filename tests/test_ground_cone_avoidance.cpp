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

void test_inner_curve_left_nominal_does_not_drag_into_cone_or_bypass_lat_cap()
{
  // Reproduces 174058 t+48.04s: cone sits on left side (y=+0.20m) with right corridor open,
  // while inner left curve wants nominal_yaw=+1.60 and road centroid sits far left (lane_err=-0.35).
  // Car must NOT be dragged full-left (+1.45 rad/s) into the cone/inner border!
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundConeAvoidance gca;
  gca.set_homography(gh);
  gca.set_config(make_ring_cfg());

  double u_c = 0.0, v_c = 0.0, u_l = 0.0, u_r = 0.0, v_tmp = 0.0;
  ground_to_pixel(gh, 0.38, 0.20, &u_c, &v_c);
  ground_to_pixel(gh, 0.38, 0.32, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.38, -0.15, &u_r, &v_tmp);

  GroundConeInput in;
  in.now_sec = 48.0;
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
  in.odom_speed_mps = 0.48;
  in.nominal_speed_mps = 0.42;
  in.nominal_yaw_rps = 1.60;
  in.line_target_valid = true;
  in.line_target_u = 0.15 * 640.0;  // lane_err = -0.35

  const GroundConeDecision d = gca.step(in);
  assert(d.phase == GroundConePhase::LOCKED);
  assert(d.side == -1);
  assert(d.yaw < 0.25);  // must steer right/around cone instead of +1.45 left into cone
  assert(in.odom_speed_mps * std::abs(d.yaw) <= 0.38 * 1.30 + 1e-6);
  std::cout << "[PASS] test_inner_curve_left_nominal_does_not_drag_into_cone_or_bypass_lat_cap\n";
}

void test_outer_left_cone_in_sharp_right_curve_preserves_right_turn_yaw()
{
  // Reproduces V3 175600 t=14.5s / t=69.5s: cone sits on outer-left (y=+0.18m) while sharp right bend
  // asks for nominal_yaw = -1.45 rad/s. Car must NOT flatten into w ~ 0 straight ahead!
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundConeAvoidance gca;
  gca.set_homography(gh);
  GroundConeConfig cfg = make_ring_cfg();
  cfg.max_lat_accel_mps2 = 0.58;
  cfg.safety_margin_m = 0.012;
  gca.set_config(cfg);

  double u_c = 0.0, v_c = 0.0, u_l = 0.0, u_r = 0.0, v_tmp = 0.0;
  ground_to_pixel(gh, 0.38, 0.18, &u_c, &v_c);
  ground_to_pixel(gh, 0.38, 0.26, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.38, -0.25, &u_r, &v_tmp);

  GroundConeInput in;
  in.now_sec = 14.5;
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
  in.odom_speed_mps = 0.42;
  in.nominal_speed_mps = 0.40;
  in.nominal_yaw_rps = -1.45;
  in.line_target_valid = true;
  in.line_target_u = 340.5 + 140.0;

  const GroundConeDecision d = gca.step(in);
  assert(d.phase == GroundConePhase::LOCKED);
  assert(d.side == -1);
  assert(d.yaw <= -1.05);  // preserves sharp right curve instead of driving straight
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

  // Reproduces V6 18.74s..19.18s: cone on left at y=+0.29m, right edge tight at y=+0.055m.
  double u_c = 0.0, v_c = 0.0, u_l = 0.0, u_r = 0.0, v_tmp = 0.0;
  ground_to_pixel(gh, 0.45, 0.35, &u_c, &v_c);
  ground_to_pixel(gh, 0.45, 0.50, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.45, 0.06, &u_r, &v_tmp);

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
  in.nominal_yaw_rps = 0.60;
  in.line_target_valid = true;
  in.line_target_u = 300.0;
  // Lock cone over 2 consecutive frames (hits >= 2 at x_body = 0.60m <= lock_dist + front_overhang).
  gca.step(in);
  in.now_sec = 18.34;
  const GroundConeDecision lock_d = gca.step(in);
  assert(lock_d.phase == GroundConePhase::LOCKED && lock_d.side == -1);
  // Physical cone keepout must never let target_y violate cone_y - (r + half_w + 0.012).
  assert(lock_d.target_y_m <= lock_d.cone_y_m - lock_d.cone_r_m - cfg.vehicle_half_width_m);

  // Close approach x=0.27m: must NOT reverse from side=-1 to +1 into cone's face!
  in.now_sec = 19.18;
  in.odom_x_m = 0.33;
  ground_to_pixel(gh, 0.12, 0.12, &u_c, &v_c);
  ground_to_pixel(gh, 0.12, 0.42, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.12, -0.08, &u_r, &v_tmp);
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  const GroundConeDecision close_d = gca.step(in);
  assert(close_d.side == -1);

  // Stale ghost lock release: old locked cone vanishes while a different closer cone appears.
  gca.reset();
  in.now_sec = 36.30;
  in.odom_x_m = 0.0;
  ground_to_pixel(gh, 0.45, 0.40, &u_c, &v_c);
  ground_to_pixel(gh, 0.45, 0.55, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.45, 0.02, &u_r, &v_tmp);
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  gca.step(in);
  in.now_sec = 36.34;
  assert(gca.step(in).phase == GroundConePhase::LOCKED);

  // Move forward slightly so old cone sits >0.315m ahead while a different closer cone appears on right
  in.odom_x_m = 0.02;
  ground_to_pixel(gh, 0.25, -0.15, &u_c, &v_c);
  ground_to_pixel(gh, 0.25, 0.20, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.25, -0.30, &u_r, &v_tmp);
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  in.now_sec = 36.55;
  const GroundConeDecision switch_d = gca.step(in);
  assert(switch_d.cone_y_m < 0.0);
  std::cout << "[PASS] test_v6_corner_cone_keepout_and_no_late_flip_or_stale_ghost\n";
}

void test_v10_roundabout_inner_cone_turn_in_lead_and_no_border_violation()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundConeAvoidance gca;
  gca.set_homography(gh);
  GroundConeConfig cfg = make_ring_cfg();
  cfg.max_lat_accel_mps2 = 0.40;
  cfg.safety_margin_m = 0.020;
  cfg.max_pass_speed_mps = 0.56;
  cfg.tight_gap_speed_mps = 0.30;
  cfg.lock_dist_m = 0.44;
  gca.set_config(cfg);

  // (a) Turning LEFT into roundabout (nominal_yaw=+0.60): enter PREVIEW at x_cam=0.52m, then LOCKED at x_cam=0.40m
  double u_c = 0.0, v_c = 0.0, u_l = 0.0, u_r = 0.0, v_tmp = 0.0;
  ground_to_pixel(gh, 0.52, 0.30, &u_c, &v_c);
  ground_to_pixel(gh, 0.52, 0.36, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.52, -0.18, &u_r, &v_tmp);

  GroundConeInput in;
  in.now_sec = 99.30;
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
  in.odom_y_m = 0.0;
  in.odom_yaw_rad = 0.0;
  in.odom_speed_mps = 0.54;
  in.nominal_speed_mps = 0.56;
  in.nominal_yaw_rps = 0.60;
  in.line_target_valid = true;
  in.line_target_u = 340.5;
  const GroundConeDecision prev_d = gca.step(in);
  assert(prev_d.phase == GroundConePhase::PREVIEW);

  // Next frame locked with side=-1 while last_cmd_yaw_ = +0.60 > 0: must widen & cap speed <= 0.44
  in.now_sec = 99.34;
  in.odom_x_m = 0.12;
  ground_to_pixel(gh, 0.40, 0.22, &u_c, &v_c);
  ground_to_pixel(gh, 0.40, 0.28, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.40, -0.22, &u_r, &v_tmp);
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  const GroundConeDecision lead_d = gca.step(in);
  assert(lead_d.phase == GroundConePhase::LOCKED);
  assert(lead_d.side == -1);
  assert(lead_d.yaw < 0.45);
  assert(lead_d.speed <= 0.44 + 1e-6);

  // (b) Squeezed pass (right_gap=0.06m -> margin<0): must NOT adopt nominal_yaw=-1.45 from adjacent-lane fallback
  in.now_sec = 99.80;
  in.odom_x_m = 0.20;
  ground_to_pixel(gh, 0.14, 0.11, &u_c, &v_c);
  ground_to_pixel(gh, 0.14, 0.48, &u_l, &v_tmp);
  ground_to_pixel(gh, 0.14, 0.00, &u_r, &v_tmp);  // right_gap = 0.11 - 0.05 - 0.0 = 0.06m (< 2*0.095)
  in.cone_u = u_c;
  in.cone_v = v_c;
  in.road_left_u = u_l;
  in.road_right_u = u_r;
  in.nominal_yaw_rps = -1.45;
  in.nominal_speed_mps = 0.35;
  const GroundConeDecision squeeze_d = gca.step(in);
  assert(squeeze_d.phase == GroundConePhase::LOCKED);
  assert(squeeze_d.chosen_margin_m < 0.02);
  assert(squeeze_d.yaw > -0.90);

  // (c) REAR_CLEAR_HOLD with !line_target_valid & side=-1: clamp away-from-cone yaw >= -0.35
  in.now_sec = 100.30;
  in.cone_seen = false;
  in.odom_x_m = 0.42;
  in.odom_speed_mps = 0.32;
  in.nominal_yaw_rps = -1.56;
  in.line_target_valid = false;
  const GroundConeDecision hold_d = gca.step(in);
  assert(hold_d.phase == GroundConePhase::REAR_CLEAR_HOLD);
  assert(hold_d.yaw >= -0.35 - 1e-6);
  std::cout << "[PASS] test_v10_roundabout_inner_cone_turn_in_lead_and_no_border_violation\n";
}

}  // namespace

int main()
{
  test_preview_does_not_override_steering_and_avoids_far_flip();
  test_rear_clear_hold_and_recovering_respect_physical_lat_accel_cap();
  test_stale_rotated_lane_edges_are_not_carried_across_cones();
  test_nominal_clearly_safe_preserves_high_pass_speed();
  test_inner_curve_left_nominal_does_not_drag_into_cone_or_bypass_lat_cap();
  test_outer_left_cone_in_sharp_right_curve_preserves_right_turn_yaw();
  test_ntp_odom_jump_and_float32_freeze_does_not_stall_rear_clear();
  test_v5_blocked_reversal_and_no_rear_hold_relock();
  test_v6_corner_cone_keepout_and_no_late_flip_or_stale_ghost();
  test_v10_roundabout_inner_cone_turn_in_lead_and_no_border_violation();
  std::cout << "ALL 10 GROUND CONE AVOIDANCE TESTS PASSED.\n";
  return 0;
}
