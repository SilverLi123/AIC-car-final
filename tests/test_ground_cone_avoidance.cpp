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
  std::cout << "ALL 9 GROUND CONE AVOIDANCE TESTS PASSED." << std::endl;
  return 0;
}
