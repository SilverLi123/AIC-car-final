#include <array>
#include <cassert>
#include <cmath>
#include <iostream>

#include "line_follower/ground_cone_trajectory_planner.hpp"
#include "line_follower/ground_corridor_tracker.hpp"

using namespace line_follower;

namespace
{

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

std::array<RawRoadSlice, 7> make_curved_slices(
  const GroundHomography & gh, double front_overhang_m, double k_road, double half_w,
  bool clip_inner_left = false)
{
  std::array<RawRoadSlice, 7> out{};
  const double xs[7] = {0.22, 0.30, 0.38, 0.48, 0.58, 0.68, 0.78};
  for (int i = 0; i < 7; ++i) {
    const double xb = xs[i];
    const double xc = xb - front_overhang_m;
    const double yc = 0.5 * k_road * xb * xb;
    double ul = 0.0, ur = 0.0, vl = 0.0, vr = 0.0;
    ground_to_pixel(gh, xc, yc + half_w, &ul, &vl);
    ground_to_pixel(gh, xc, yc - half_w, &ur, &vr);
    out[i].valid = true;
    out[i].v_img = vl;
    out[i].left_u = clip_inner_left ? 2.0 : std::clamp(ul, 0.0, 639.0);
    out[i].right_u = std::clamp(ur, 0.0, 639.0);
    out[i].left_bounded = (!clip_inner_left) && (ul > 16.0 && ul < 620.0);
    out[i].right_bounded = (ur > 16.0 && ur < 620.0);
  }
  return out;
}

void test_multislice_corridor_reconstruction_and_clipped_curve()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundCorridorTracker tracker;
  tracker.set_homography(gh);

  // Feed 3 unclipped two-sided frames first to learn road width (~0.46m) and populate odom history
  for (int k = 0; k < 3; ++k) {
    auto slices = make_curved_slices(gh, 0.155, 0.85, 0.23, false);
    const auto cor = tracker.update(
      1.0 + 0.04 * k, true, 0.02 * k, 0.0, 0.0, 0.155,
      slices.data(), slices.size(), 0.40, 0.50);
    assert(cor.valid);
    assert(cor.num_slices >= 5U);
  }

  // Now clip left (inner) edge completely on curved road: corridor must reconstruct y_left accurately!
  auto clipped = make_curved_slices(gh, 0.155, 0.85, 0.23, true);
  const auto cor_clip = tracker.update(
    1.12, true, 0.06, 0.0, 0.0, 0.155,
    clipped.data(), clipped.size(), 0.40, 0.50);
  assert(cor_clip.valid);
  double yl = 0.0, yr = 0.0, conf = 0.0;
  cor_clip.bounds_at(0.48, &yl, &yr, &conf);
  const double expected_yc = 0.5 * 0.85 * 0.48 * 0.48;
  assert(std::abs(0.5 * (yl + yr) - expected_yc) < 0.05);
  assert(std::abs((yl - yr) - 0.46) < 0.05);
  std::cout << "[PASS] test_multislice_corridor_reconstruction_and_clipped_curve\n";
}

void test_nominal_clearly_safe_zero_unnecessary_deviation()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundCorridorTracker tracker;
  tracker.set_homography(gh);
  GroundConeTrajectoryPlanner planner;
  planner.set_homography(gh);

  auto slices = make_curved_slices(gh, 0.155, 0.0, 0.24, false);
  const auto cor = tracker.update(2.0, true, 0.0, 0.0, 0.0, 0.155, slices.data(), slices.size(), 0.0, 0.45);

  // Far cone tucked safely near left border (y_body = +0.20m -> right edge of cone at +0.145m vs car half-width 0.095m)
  double uc = 0.0, vc = 0.0;
  ground_to_pixel(gh, 0.50, 0.21, &uc, &vc);

  ConeTrajInput in;
  in.now_sec = 2.0;
  in.corridor = cor;
  in.odom_valid = true;
  in.odom_speed_mps = 0.45;
  in.nominal_speed_mps = 0.45;
  in.nominal_yaw_rps = 0.0;
  in.num_cones = 1U;
  in.cones[0] = {true, uc, vc, uc - 6.0, uc + 6.0};
  const auto dec = planner.step(in);
  assert(dec.phase == ConeTrajPhase::PREVIEW);
  assert(!dec.override_control);
  assert(std::abs(dec.yaw) < 0.08);
  assert(dec.min_cone_clear_m >= planner.config().min_cone_clearance_m);
  std::cout << "[PASS] test_nominal_clearly_safe_zero_unnecessary_deviation\n";
}

void test_obb_and_footprint_respect_cone_and_border_constraints()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundCorridorTracker tracker;
  tracker.set_homography(gh);
  GroundConeTrajectoryPlanner planner;
  planner.set_homography(gh);

  auto slices = make_curved_slices(gh, 0.155, 0.0, 0.24, false);
  const auto cor = tracker.update(3.0, true, 0.0, 0.0, 0.0, 0.155, slices.data(), slices.size(), 0.0, 0.50);

  // Center-left cone blocking nominal path at x_cam = 0.35m (x_body = 0.505m, y = +0.04m)
  double uc = 0.0, vc = 0.0;
  ground_to_pixel(gh, 0.35, 0.04, &uc, &vc);

  ConeTrajInput in;
  in.now_sec = 3.0;
  in.corridor = cor;
  in.odom_valid = true;
  in.odom_speed_mps = 0.50;
  in.nominal_speed_mps = 0.50;
  in.nominal_yaw_rps = 0.0;
  in.num_cones = 1U;
  in.cones[0] = {true, uc, vc, uc - 7.0, uc + 7.0};
  const auto dec = planner.step(in);
  assert(dec.phase == ConeTrajPhase::AVOIDING);
  assert(dec.override_control);
  assert(dec.side == -1);  // wider gap is on the right
  assert(dec.yaw < -0.15);
  assert(!dec.infeasible_blocked);
  assert(dec.min_cone_clear_m >= planner.config().min_cone_clearance_m);
  assert(dec.min_border_clear_m >= planner.config().min_border_clearance_m);
  std::cout << "[PASS] test_obb_and_footprint_respect_cone_and_border_constraints\n";
}

void test_infeasible_pinch_triggers_safe_stop_never_drives_off_track()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundCorridorTracker tracker;
  tracker.set_homography(gh);
  GroundConeTrajectoryPlanner planner;
  planner.set_homography(gh);

  // Narrow 0.36m road (hw = 0.18m) with cone dead-center -> left_gap ~0.125 < 0.19, right_gap ~0.125 < 0.19!
  auto slices = make_curved_slices(gh, 0.155, 0.0, 0.18, false);
  const auto cor = tracker.update(4.0, true, 0.0, 0.0, 0.0, 0.155, slices.data(), slices.size(), 0.0, 0.45);

  double uc = 0.0, vc = 0.0;
  ground_to_pixel(gh, 0.30, 0.0, &uc, &vc);

  ConeTrajInput in;
  in.now_sec = 4.0;
  in.corridor = cor;
  in.odom_valid = true;
  in.odom_speed_mps = 0.45;
  in.nominal_speed_mps = 0.45;
  in.nominal_yaw_rps = 0.0;
  in.num_cones = 1U;
  in.cones[0] = {true, uc, vc, uc - 7.0, uc + 7.0};
  const auto dec = planner.step(in);
  assert(dec.phase == ConeTrajPhase::INFEASIBLE_STOP);
  assert(dec.override_control);
  assert(dec.infeasible_blocked);
  assert(dec.speed == 0.0);
  assert(dec.yaw == 0.0);
  std::cout << "[PASS] test_infeasible_pinch_triggers_safe_stop_never_drives_off_track\n";
}

void test_proactive_pre_braking_slows_before_close_tight_cone()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundCorridorTracker tracker;
  tracker.set_homography(gh);
  GroundConeTrajectoryPlanner planner;
  planner.set_homography(gh);

  auto slices = make_curved_slices(gh, 0.155, 0.0, 0.22, false);
  const auto cor = tracker.update(5.0, true, 0.0, 0.0, 0.0, 0.155, slices.data(), slices.size(), 0.0, 0.68);

  // Close cone at high entry speed 0.68 m/s requiring crisp lateral shift
  double uc = 0.0, vc = 0.0;
  ground_to_pixel(gh, 0.22, 0.02, &uc, &vc);

  ConeTrajInput in;
  in.now_sec = 5.0;
  in.corridor = cor;
  in.odom_valid = true;
  in.odom_speed_mps = 0.68;
  in.nominal_speed_mps = 0.68;
  in.nominal_yaw_rps = 0.0;
  in.num_cones = 1U;
  in.cones[0] = {true, uc, vc, uc - 7.0, uc + 7.0};
  const auto dec = planner.step(in);
  assert(dec.override_control);
  assert(dec.recommended_speed_cap_mps < 0.56);
  assert(dec.speed < 0.56);
  std::cout << "[PASS] test_proactive_pre_braking_slows_before_close_tight_cone\n";
}

void test_ntp_odom_jump_resets_safely()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundCorridorTracker tracker;
  tracker.set_homography(gh);
  GroundConeTrajectoryPlanner planner;
  planner.set_homography(gh);

  auto slices = make_curved_slices(gh, 0.155, 0.0, 0.23, false);
  const auto cor1 = tracker.update(6.0, true, 1.0, 0.0, 0.0, 0.155, slices.data(), slices.size(), 0.0, 0.45);
  double uc = 0.0, vc = 0.0;
  ground_to_pixel(gh, 0.35, 0.02, &uc, &vc);
  ConeTrajInput in;
  in.now_sec = 6.0;
  in.corridor = cor1;
  in.odom_valid = true;
  in.odom_x_m = 1.0;
  in.odom_speed_mps = 0.45;
  in.nominal_speed_mps = 0.45;
  in.num_cones = 1U;
  in.cones[0] = {true, uc, vc, uc - 6.0, uc + 6.0};
  auto d1 = planner.step(in);
  assert(d1.phase == ConeTrajPhase::AVOIDING);

  // Inject +3.0m NTP odom jump with cone gone -> resets safely instead of locking ghost cone
  in.now_sec = 6.04;
  in.odom_x_m = 4.0;
  in.num_cones = 0U;
  in.cones[0].seen = false;
  in.corridor = tracker.update(6.04, true, 4.0, 0.0, 0.0, 0.155, slices.data(), slices.size(), 0.0, 0.45);
  auto d2 = planner.step(in);
  assert(d2.phase == ConeTrajPhase::IDLE);
  std::cout << "[PASS] test_ntp_odom_jump_resets_safely\n";
}

}  // namespace

int main()
{
  test_multislice_corridor_reconstruction_and_clipped_curve();
  test_nominal_clearly_safe_zero_unnecessary_deviation();
  test_obb_and_footprint_respect_cone_and_border_constraints();
  test_infeasible_pinch_triggers_safe_stop_never_drives_off_track();
  test_proactive_pre_braking_slows_before_close_tight_cone();
  test_ntp_odom_jump_resets_safely();
  std::cout << "ALL 6 GROUND CONE TRAJ PLANNER TESTS PASSED.\n";
  return 0;
}
