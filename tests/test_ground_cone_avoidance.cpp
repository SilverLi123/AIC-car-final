#include "line_follower/ground_cone_avoidance.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

using line_follower::GroundConeAvoidance;
using line_follower::GroundConeConfig;
using line_follower::GroundConeDecision;
using line_follower::GroundConeInput;
using line_follower::GroundConePhase;
using line_follower::GroundHomography;

namespace {

GroundHomography load_checked_homography()
{
  GroundHomography h;
  const bool loaded = h.load_from_json_with_search(
    "/Users/silver/Downloads/AIC_car_final/src/line_follow_ws/src/line_follower/config/precision_parking/ground_checked_20261030.json");
  assert(loaded);
  assert(h.valid);
  return h;
}

void test_homography_projection_and_track_width()
{
  const GroundHomography h = load_checked_homography();
  double xf = 0.0, yl = 0.0, yr = 0.0;
  assert(h.pixel_to_ground(0.0, 236.0, &xf, &yl));
  assert(std::abs(xf - 0.654) < 0.02);
  assert(h.pixel_to_ground(639.0, 236.0, &xf, &yr));
  assert(yl - yr > 1.25 && yl - yr < 1.35);

  double xf_near = 0.0, yc = 0.0;
  assert(h.pixel_to_ground(340.5, 438.0, &xf_near, &yc));
  assert(std::abs(xf_near - 0.100) < 0.01);
  assert(std::abs(yc) < 0.01);

  // Typical white lane (~250px wide at v=300) projects cleanly to ~0.47m
  double x300 = 0.0, y_l300 = 0.0, y_r300 = 0.0;
  assert(h.pixel_to_ground(80.0, 300.0, &x300, &y_l300));
  assert(h.pixel_to_ground(575.0, 300.0, &x300, &y_r300));
  assert(std::abs((y_l300 - y_r300) - 0.47) < 0.03);
}

void test_single_and_dual_clipped_edge_inference_never_stalls()
{
  GroundConeAvoidance gca;
  gca.set_homography(load_checked_homography());

  // Single-edge clipped (left tape out of FOV u=0, right tape visible at u=540)
  for (int i = 0; i < 4; ++i) {
    GroundConeInput in;
    in.now_sec = 1.0 + 0.04 * i;
    in.cone_seen = true;
    in.cone_u = 420.0;
    in.cone_v = 330.0;
    in.cone_left_u = 400.0;
    in.cone_right_u = 445.0;
    in.road_edges_valid = true;
    in.road_left_u = 0.0;
    in.road_right_u = 540.0;
    in.road_left_bounded = false;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = 0.04 * 0.4 * i;
    in.odom_speed_mps = 0.45;
    in.nominal_speed_mps = 0.55;
    in.nominal_yaw_rps = 0.30;

    const GroundConeDecision dec = gca.step(in);
    assert(dec.override_control);
    assert(dec.speed >= 0.22);  // Never dead-stops (v=0) like legacy geometry_unknown_locked!
    assert(dec.side == 1);      // Cone is on right side -> pass LEFT (side=+1)
    assert(dec.yaw > 0.0);
  }
}

void test_swept_footprint_and_curve_preslowdown()
{
  // Wide straight gap allows higher speed than tight sharp curve with swept overhang penalty
  auto run_eval = [](double nom_v, double nom_w, double cone_u, double cone_v) {
    GroundConeAvoidance gca;
    gca.set_homography(load_checked_homography());
    GroundConeDecision dec{};
    for (int i = 0; i < 4; ++i) {
      GroundConeInput in;
      in.now_sec = 2.0 + 0.04 * i;
      in.cone_seen = true;
      in.cone_u = cone_u;
      in.cone_v = cone_v;
      in.cone_left_u = cone_u - 22.0;
      in.cone_right_u = cone_u + 22.0;
      in.road_edges_valid = true;
      in.road_left_u = 100.0;
      in.road_right_u = 560.0;
      in.road_left_bounded = true;
      in.road_right_bounded = true;
      in.odom_valid = true;
      in.odom_x_m = 0.02 * i;
      in.odom_speed_mps = nom_v;
      in.nominal_speed_mps = nom_v;
      in.nominal_yaw_rps = nom_w;
      dec = gca.step(in);
    }
    return dec;
  };

  const GroundConeDecision straight_wide = run_eval(0.55, 0.0, 500.0, 290.0);
  const GroundConeDecision tight_curve = run_eval(0.55, 1.4, 340.0, 320.0);
  assert(straight_wide.override_control && tight_curve.override_control);
  assert(tight_curve.req_width_m > straight_wide.req_width_m + 0.02);  // Curvature swept penalty active
  assert(tight_curve.speed < straight_wide.speed);
  assert(tight_curve.phase == GroundConePhase::LOCKED);
}

void test_odom_rear_clearance_hold_and_cosine_recovery()
{
  GroundConeAvoidance gca;
  gca.set_homography(load_checked_homography());

  double t = 0.0;
  double x = 0.0;
  const double v = 0.40;
  const double dt = 0.04;

  // 1) Approach cone on LEFT of corridor (cone_u=240 -> pass RIGHT side=-1)
  GroundConeDecision dec{};
  for (int i = 0; i < 6; ++i) {
    t += dt;
    x += v * dt;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = true;
    in.cone_u = 250.0;
    in.cone_v = 330.0 + 18.0 * i;  // approaching bottom edge of FOV
    in.cone_left_u = 225.0;
    in.cone_right_u = 275.0;
    in.road_edges_valid = true;
    in.road_left_u = 90.0;
    in.road_right_u = 570.0;
    in.road_left_bounded = true;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = x;
    in.odom_speed_mps = v;
    in.nominal_speed_mps = 0.55;
    in.nominal_yaw_rps = 0.0;
    dec = gca.step(in);
  }
  assert(dec.phase == GroundConePhase::LOCKED);
  assert(dec.side == -1);

  // 2) Cone exits FOV (!cone_seen), robot moves slowly forward: MUST stay in REAR_CLEAR_HOLD!
  bool saw_hold = false;
  bool saw_recover = false;
  for (int i = 0; i < 65; ++i) {
    t += dt;
    x += 0.35 * dt;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = false;
    in.odom_valid = true;
    in.odom_x_m = x;
    in.odom_speed_mps = 0.35;
    in.nominal_speed_mps = 0.55;
    in.nominal_yaw_rps = 1.20;  // Strong left nominal pull trying to cut back early into cone!
    dec = gca.step(in);
    if (dec.phase == GroundConePhase::REAR_CLEAR_HOLD) {
      saw_hold = true;
      // While cone is beside body, left return yaw is bounded (prevents rear wheel clipping cone)
      assert(dec.yaw <= 0.75);
    } else if (dec.phase == GroundConePhase::RECOVERING) {
      saw_recover = true;
    } else if (dec.phase == GroundConePhase::IDLE) {
      break;
    }
  }
  assert(saw_hold);
  assert(saw_recover);
  assert(dec.phase == GroundConePhase::IDLE);
}

void test_consumed_cone_suppression_and_reset()
{
  GroundConeAvoidance gca;
  gca.set_homography(load_checked_homography());

  // Lock cone at world x ≈ 0.45m, pass past it to x = 0.90m until IDLE
  double t = 0.0;
  for (int i = 0; i < 4; ++i) {
    t += 0.04;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = true;
    in.cone_u = 440.0;
    in.cone_v = 330.0;
    in.cone_left_u = 420.0;
    in.cone_right_u = 460.0;
    in.road_edges_valid = true;
    in.road_left_u = 80.0;
    in.road_right_u = 560.0;
    in.road_left_bounded = true;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = 0.02 * i;
    in.odom_speed_mps = 0.40;
    in.nominal_speed_mps = 0.50;
    gca.step(in);
  }
  double x = 0.15;
  for (int i = 0; i < 35; ++i) {
    t += 0.04;
    x += 0.03;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = false;
    in.odom_valid = true;
    in.odom_x_m = x;
    in.odom_speed_mps = 0.40;
    in.nominal_speed_mps = 0.50;
    const auto d = gca.step(in);
    if (d.phase == GroundConePhase::IDLE) {
      break;
    }
  }
  gca.reset();
  GroundConeInput idle_in;
  idle_in.now_sec = t + 0.04;
  idle_in.cone_seen = false;
  const auto after_reset = gca.step(idle_in);
  assert(after_reset.phase == GroundConePhase::IDLE);
  assert(!after_reset.override_control);
}

void test_hard_border_clamp_and_edge_taper_prevents_line_pressing()
{
  GroundConeAvoidance gca;
  gca.set_homography(load_checked_homography());

  // Cone on left side of corridor (pass RIGHT side=-1) while car is already near right border
  // (line_target_u shifted left: 0.25 -> lane_err = -0.25).
  // Expect y_target clamped inside border_hard_right and delta_yaw tapered smoothly.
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
    in.line_target_u = 160.0;  // cx = 0.25 -> lane_err = -0.25 (near right edge when side=-1)
    dec = gca.step(in);
  }
  assert(dec.override_control);
  assert(dec.side == -1);
  // With lane_err = -0.25, delta_yaw is tapered (~8%), so yaw stays near nominal_yaw instead of pushing off-track
  assert(dec.yaw > 0.35);
}

void test_rear_clear_hold_curve_edge_emergency_never_drives_off_curve()
{
  GroundConeAvoidance gca;
  gca.set_homography(load_checked_homography());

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

  // Reproduce Ep 1: cone just exited FOV in sharp left curve (nominal_yaw = +2.0, cx = 0.18 -> u = 115)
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
}

void test_vanished_far_cone_in_hairpin_releases_cleanly()
{
  GroundConeAvoidance gca;
  gca.set_homography(load_checked_homography());

  // Lock cone ahead on left/center (pass RIGHT side=-1), then turn sharply right (+dx, yaw=-0.80 rad)
  // so cone ends up far laterally (|cone_y| > 0.30m) while still ahead (cone_x > front_overhang + 0.14).
  double t = 20.0;
  for (int i = 0; i < 4; ++i) {
    t += 0.04;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = true;
    in.cone_u = 280.0;
    in.cone_v = 270.0;  // ~0.39m ahead cam => ~0.54m body (locks cleanly)
    in.cone_left_u = 260.0;
    in.cone_right_u = 300.0;
    in.road_edges_valid = true;
    in.road_left_u = 90.0;
    in.road_right_u = 560.0;
    in.road_left_bounded = true;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = 0.015 * i;
    in.odom_yaw_rad = 0.0;
    in.odom_speed_mps = 0.40;
    in.nominal_speed_mps = 0.50;
    in.nominal_yaw_rps = -0.30;
    gca.step(in);
  }

  // Simulate car turning right (-0.70 rad) so cone disappears far to left (cone_y > 0.30m) while still ahead (> 0.295m)
  t += 0.04;
  GroundConeInput after;
  after.now_sec = t;
  after.cone_seen = false;
  after.odom_valid = true;
  after.odom_x_m = 0.06;
  after.odom_y_m = -0.04;
  after.odom_yaw_rad = -0.70;
  after.odom_speed_mps = 0.45;
  after.nominal_speed_mps = 0.45;
  after.nominal_yaw_rps = -1.10;
  const GroundConeDecision dec = gca.step(after);
  assert(dec.phase == GroundConePhase::IDLE);
  assert(!dec.override_control);
}

void test_scurve_wrong_preview_side_flips_to_open_inside_gap()
{
  // Case A: Re-evaluate stale far preview_side_ at lock time when curve opens inside gap.
  {
    GroundConeAvoidance gca;
    gca.set_homography(load_checked_homography());

    double t = 30.0;
    // Far preview (v=240 -> ~0.59m cam): road_left_u=200, road_right_u=470 (~0.52m width),
    // cone_u=280 -> rg > lg + 0.04 -> preview_side_ = -1.
    for (int i = 0; i < 2; ++i) {
      t += 0.04;
      GroundConeInput in;
      in.now_sec = t;
      in.cone_seen = true;
      in.cone_u = 280.0;
      in.cone_v = 240.0;
      in.cone_left_u = 265.0;
      in.cone_right_u = 295.0;
      in.road_edges_valid = true;
      in.road_left_u = 200.0;
      in.road_right_u = 470.0;
      in.road_left_bounded = true;
      in.road_right_bounded = true;
      in.odom_valid = true;
      in.odom_x_m = 0.015 * i;
      in.odom_speed_mps = 0.40;
      in.nominal_speed_mps = 0.45;
      in.nominal_yaw_rps = 0.10;
      const auto pdec = gca.step(in);
      assert(pdec.phase == GroundConePhase::PREVIEW);
      assert(pdec.side == -1);
    }

    // Approach into left S-curve (car turns left yaw=+0.45 rad while cone sits at outer right border):
    // In body frame cone_y shifts to right (~ -0.12m -> lg >= 0.26m, rg <= 0.11m), and lock triggers <= 0.555m.
    GroundConeDecision dec{};
    for (int i = 0; i < 6; ++i) {
      t += 0.04;
      GroundConeInput in;
      in.now_sec = t;
      in.cone_seen = true;
      in.cone_u = 430.0;
      in.cone_v = 295.0 + 7.0 * i;
      in.cone_left_u = 410.0;
      in.cone_right_u = 450.0;
      in.road_edges_valid = true;
      in.road_left_u = 90.0;
      in.road_right_u = 530.0;
      in.road_left_bounded = true;
      in.road_right_bounded = true;
      in.odom_valid = true;
      in.odom_x_m = 0.22 + 0.015 * i;
      in.odom_y_m = 0.04 + 0.015 * i;
      in.odom_yaw_rad = 0.32 + 0.04 * i;
      in.odom_speed_mps = 0.40;
      in.nominal_speed_mps = 0.40;
      in.nominal_yaw_rps = 0.90;
      dec = gca.step(in);
    }
    assert(dec.phase == GroundConePhase::LOCKED);
    assert(dec.side == 1);  // Flipped cleanly to open left inside gap!
    assert(dec.yaw >= 0.90);
  }

  // Case B: Post-lock impassable-side rescue when a locked side becomes impassable before bumper.
  {
    GroundConeAvoidance gca;
    gca.set_homography(load_checked_homography());

    double t = 40.0;
    // Lock side = -1 at ~0.52m body (v=274, road_left_u=110, road_right_u=520 -> cone_u=240 gives rg > lg)
    for (int i = 0; i < 3; ++i) {
      t += 0.04;
      GroundConeInput in;
      in.now_sec = t;
      in.cone_seen = true;
      in.cone_u = 240.0;
      in.cone_v = 274.0;
      in.cone_left_u = 223.0;
      in.cone_right_u = 257.0;
      in.road_edges_valid = true;
      in.road_left_u = 110.0;
      in.road_right_u = 520.0;
      in.road_left_bounded = true;
      in.road_right_bounded = true;
      in.odom_valid = true;
      in.odom_x_m = 0.01 * i;
      in.odom_speed_mps = 0.40;
      in.nominal_speed_mps = 0.45;
      in.nominal_yaw_rps = 0.20;
      gca.step(in);
    }

    // Now car turns left into S-curve at v=295..305 (cone_x > 0.315m): right gap collapses (< 0.14m) while left opens (> 0.28m).
    GroundConeDecision rescue{};
    for (int i = 0; i < 3; ++i) {
      t += 0.04;
      GroundConeInput in;
      in.now_sec = t;
      in.cone_seen = true;
      in.cone_u = 445.0;
      in.cone_v = 295.0 + 4.0 * i;
      in.cone_left_u = 425.0;
      in.cone_right_u = 465.0;
      in.road_edges_valid = true;
      in.road_left_u = 90.0;
      in.road_right_u = 530.0;
      in.road_left_bounded = true;
      in.road_right_bounded = true;
      in.odom_valid = true;
      in.odom_x_m = 0.06 + 0.015 * i;
      in.odom_y_m = 0.02 + 0.015 * i;
      in.odom_yaw_rad = 0.45 + 0.04 * i;
      in.odom_speed_mps = 0.40;
      in.nominal_speed_mps = 0.40;
      in.nominal_yaw_rps = 0.85;
      rescue = gca.step(in);
    }
    assert(rescue.phase == GroundConePhase::LOCKED);
    assert(rescue.side == 1);
  }
}

void test_sharp_left_scurve_clipped_inner_edge_defers_lock()
{
  GroundConeAvoidance gca;
  gca.set_homography(load_checked_homography());

  // Reproduce 203106 Lap 5 last S-curve: sharp left turn (nominal_yaw = +1.50),
  // cone ahead in S-curve with left road edge clipped out of FOV (road_left_bounded=false).
  // Must stay in PREVIEW without fighting nominal left steering, then cleanly lock side=+1 once both edges appear.
  // Seed last_cmd_yaw_ with nominal curve entry before the cone appears.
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
    in.cone_v = 288.0 + 4.0 * i;  // x_cam ~ 0.34m -> x_body ~ 0.495m
    in.cone_left_u = 165.0;
    in.cone_right_u = 195.0;
    in.road_edges_valid = true;
    in.road_left_u = 8.0;  // clipped at left FOV border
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

  // Closer S-curve frame: car has turned left (+0.65 rad) and moved forward-left,
  // bringing the same physical cone to the right side of the road while left corridor opens up.
  GroundConeDecision locked{};
  for (int i = 0; i < 2; ++i) {
    t += 0.04;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = true;
    in.cone_u = 420.0;
    in.cone_v = 345.0 + 10.0 * i;  // x_cam <= 0.25m -> x_body <= 0.405m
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
}

void test_finish_hairpin_close_cone_keeps_full_yaw_and_low_speed()
{
  GroundConeAvoidance gca;
  auto cfg = gca.config();
  cfg.max_yaw_rate_rps = 2.15;
  cfg.max_lat_accel_mps2 = 0.41;
  gca.set_config(cfg);
  gca.set_homography(load_checked_homography());

  // Reproduce V4 Lap 2 finish hairpin (fin_c -> fin_d):
  // Left hairpin turning at nominal_yaw=+1.40, cone locks LEFT (side=+1) and sweeps to x~0.24m, y~-0.05m
  // (cone still inside vehicle swept envelope: lat_clear_now = +0.05m < close_safe_lat = 0.175m).
  double t = 60.0;
  {
    GroundConeInput init_in;
    init_in.now_sec = t;
    init_in.cone_seen = false;
    init_in.odom_valid = true;
    init_in.nominal_speed_mps = 0.37;
    init_in.nominal_yaw_rps = 1.40;
    gca.step(init_in);
  }
  GroundConeDecision dec{};
  // Realistic left-hairpin trajectory matching fin_b..fin_d:
  // Road corridor itself curves left (road_left_u=15, road_right_u=510), while cone sits
  // on the outer-right side of the curve (u: 325->365) so left_gap > right_gap (side=+1)
  // and cone enters close inside swept envelope (x_body ~ 0.30m, y ~ -0.01m).
  const double us[] = {325.0, 335.0, 345.0, 355.0, 365.0};
  const double vs[] = {290.0, 315.0, 340.0, 365.0, 385.0};
  for (int i = 0; i < 5; ++i) {
    t += 0.04;
    GroundConeInput in;
    in.now_sec = t;
    in.cone_seen = true;
    in.cone_u = us[i];
    in.cone_v = vs[i];
    in.cone_left_u = us[i] - 25.0;
    in.cone_right_u = us[i] + 25.0;
    in.road_edges_valid = true;
    in.road_left_u = 15.0;
    in.road_right_u = 510.0;
    in.road_left_bounded = true;
    in.road_right_bounded = true;
    in.odom_valid = true;
    in.odom_x_m = 0.015 * i;
    in.odom_y_m = 0.004 * i;
    in.odom_yaw_rad = 0.06 * i;
    in.odom_speed_mps = 0.30;
    in.nominal_speed_mps = 0.37;
    in.nominal_yaw_rps = 1.40;
    dec = gca.step(in);
  }
  assert(dec.phase == GroundConePhase::LOCKED);
  assert(dec.side == 1);
  assert(dec.speed <= 0.23);
  assert(dec.yaw >= 1.80);
}

void test_early_curve_entry_outer_cone_slows_and_never_steers_outward()
{
  GroundConeAvoidance gca;
  auto cfg = gca.config();
  cfg.max_yaw_rate_rps = 2.15;
  cfg.max_lat_accel_mps2 = 0.41;
  gca.set_config(cfg);
  gca.set_homography(load_checked_homography());

  // Reproduce V5 Lap 2 early curve entry (1953.46):
  // Car begins curving left (nominal_yaw=+0.45, nominal_speed=0.60) with left edge clipped off-FOV
  // and right edge visible (y_road_right inferred inside right tape), while cone sits near y≈+0.42m.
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
}

void test_urgent_close_dodge_low_speed_reaches_full_steering_lock()
{
  GroundConeAvoidance gca;
  auto cfg = gca.config();
  cfg.max_yaw_rate_rps = 2.15;
  cfg.max_lat_accel_mps2 = 0.41;
  gca.set_config(cfg);
  gca.set_homography(load_checked_homography());

  // Reproduce V5 Lap 2 close dodge where speed drops to 0.22..0.25 m/s:
  // previously delta_kappa * v_ctrl choked steering below full lock; must reach >= 1.95 rad/s.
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
}

void test_sharp_bend_outer_cone_locks_early_full_inward()
{
  GroundConeAvoidance gca;
  auto cfg = gca.config();
  cfg.max_yaw_rate_rps = 2.15;
  cfg.max_lat_accel_mps2 = 0.41;
  gca.set_config(cfg);
  gca.set_homography(load_checked_homography());

  // Reproduce V8 Lap 1/2: sharp left bend (nominal_yaw=1.65) sees outer-arc cone around
  // x~0.47m, with lg~0.22m >= 0.19m and rg~0.16m < car_w=0.19m. Must LOCK side=+1
  // early within 2 frames at full inward lock (>=1.95 rad/s) and <=0.23 m/s.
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
}

void test_sharp_bend_clipped_outer_cone_full_preview_hug_not_attenuated()
{
  GroundConeAvoidance gca;
  auto cfg = gca.config();
  cfg.max_yaw_rate_rps = 2.15;
  cfg.max_lat_accel_mps2 = 0.41;
  gca.set_config(cfg);
  gca.set_homography(load_checked_homography());

  // Reproduce V8 Lap 3: sharp left bend (nominal_yaw=1.39) sees cone around x~0.49m, y~+0.34m
  // with inner left edge clipped off-FOV (road_left_bounded=false) and line_target_u=200
  // (lane_err=-0.1875 < -0.14). PREVIEW must immediately command strong inward hug (>=1.90)
  // without sign-bug attenuation, and drop speed to <=0.23 m/s.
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
}

}  // namespace

int main()
{
  test_homography_projection_and_track_width();
  test_single_and_dual_clipped_edge_inference_never_stalls();
  test_swept_footprint_and_curve_preslowdown();
  test_odom_rear_clearance_hold_and_cosine_recovery();
  test_consumed_cone_suppression_and_reset();
  test_hard_border_clamp_and_edge_taper_prevents_line_pressing();
  test_rear_clear_hold_curve_edge_emergency_never_drives_off_curve();
  test_vanished_far_cone_in_hairpin_releases_cleanly();
  test_scurve_wrong_preview_side_flips_to_open_inside_gap();
  test_sharp_left_scurve_clipped_inner_edge_defers_lock();
  test_finish_hairpin_close_cone_keeps_full_yaw_and_low_speed();
  test_early_curve_entry_outer_cone_slows_and_never_steers_outward();
  test_urgent_close_dodge_low_speed_reaches_full_steering_lock();
  test_sharp_bend_outer_cone_locks_early_full_inward();
  test_sharp_bend_clipped_outer_cone_full_preview_hug_not_attenuated();
  std::cout << "ALL 15 GROUND CONE AVOIDANCE TESTS PASSED." << std::endl;
  return 0;
}
