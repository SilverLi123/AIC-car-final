#include <array>
#include <cassert>
#include <chrono>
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

void test_all_one_sided_sharp_curve_and_off_corridor_cone()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundCorridorTracker tracker;
  tracker.set_homography(gh);
  GroundConeTrajectoryPlanner planner;
  planner.set_homography(gh);

  // Warm up 2 normal frames, then sharp left curve (k=1.60) with left edge completely clipped (all one-sided!)
  auto make_arc_slices = [&](double kappa, bool clip_left) {
    std::array<RawRoadSlice, 7> out{};
    const double R = 1.0 / kappa;
    const double xs[7] = {0.26, 0.34, 0.42, 0.50, 0.58, 0.66, 0.74};
    for (int i = 0; i < 7; ++i) {
      const double th = std::asin(std::clamp(xs[i] / R, -0.85, 0.85));
      const double cx = R * std::sin(th);
      const double cy = R * (1.0 - std::cos(th));
      // Horizontal-row road intercept along image row of cx (approximate camera row slice):
      const double half_w_hor = 0.23 / std::max(0.45, std::cos(th));
      double ul = 0.0, ur = 0.0, vl = 0.0, vr = 0.0;
      ground_to_pixel(gh, cx - 0.155, cy + half_w_hor, &ul, &vl);
      ground_to_pixel(gh, cx - 0.155, cy - half_w_hor, &ur, &vr);
      out[i].valid = true;
      out[i].v_img = vl;
      out[i].left_u = clip_left ? 2.0 : std::clamp(ul, 0.0, 639.0);
      out[i].right_u = std::clamp(ur, 0.0, 639.0);
      out[i].left_bounded = (!clip_left) && (ul > 16.0 && ul < 620.0);
      out[i].right_bounded = (ur > 16.0 && ur < 620.0);
    }
    return out;
  };
  for (int k = 0; k < 2; ++k) {
    auto s0 = make_arc_slices(1.60, false);
    tracker.update(10.0 + 0.04 * k, true, 0.02 * k, 0.0, 0.0, 0.155, s0.data(), s0.size(), 0.70, 0.40);
  }
  auto one_sided = make_arc_slices(1.60, true);
  const auto cor = tracker.update(
    10.08, true, 0.04, 0.0, 0.0, 0.155, one_sided.data(), one_sided.size(), 0.70, 0.40);
  assert(cor.valid);
  assert(cor.poly_count >= 5U);

  // Inner-left cone on the curve: placed +0.07m inside left of arc center -> wider passage is RIGHT (side=-1)
  double uc = 0.0, vc = 0.0;
  const double R = 1.0 / 1.60;
  const double th_c = std::asin(std::clamp(0.495 / R, -0.85, 0.85));
  const double cx_cone = R * std::sin(th_c) - std::sin(th_c) * 0.07;
  const double cy_cone = R * (1.0 - std::cos(th_c)) + std::cos(th_c) * 0.07;
  ground_to_pixel(gh, cx_cone - 0.155, cy_cone, &uc, &vc);

  ConeTrajInput in;
  in.now_sec = 10.08;
  in.corridor = cor;
  in.odom_valid = true;
  in.odom_x_m = 0.04;
  in.odom_speed_mps = 0.40;
  in.nominal_speed_mps = 0.40;
  in.nominal_yaw_rps = 0.64;
  in.num_cones = 1U;
  in.cones[0] = {true, uc, vc, uc - 6.0, uc + 6.0};
  const auto dec = planner.step(in);
  assert(dec.phase == ConeTrajPhase::AVOIDING);
  assert(dec.side == -1);
  assert(dec.min_border_clear_m >= -0.02);

  // Separate planner: off-corridor cone placed 0.35m outside outer right curve normal must stay PREVIEW/IDLE without AVOIDING
  GroundConeTrajectoryPlanner p_off;
  p_off.set_homography(gh);
  double uo = 0.0, vo = 0.0;
  const double cx_out = R * std::sin(th_c) + std::sin(th_c) * 0.35;
  const double cy_out = R * (1.0 - std::cos(th_c)) - std::cos(th_c) * 0.35;
  ground_to_pixel(gh, cx_out - 0.155, cy_out, &uo, &vo);
  ConeTrajInput in_off = in;
  in_off.cones[0] = {true, uo, vo, uo - 5.0, uo + 5.0};
  const auto dec_off = p_off.step(in_off);
  assert(dec_off.phase != ConeTrajPhase::AVOIDING);
  std::cout << "[PASS] test_all_one_sided_sharp_curve_and_off_corridor_cone\n";
}

void test_multi_frame_blocked_confirm_and_performance()
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundCorridorTracker tracker;
  tracker.set_homography(gh);
  GroundConeTrajectoryPlanner planner;
  planner.set_homography(gh);
  auto cfg = planner.config();
  cfg.blocked_confirm_frames = 4;
  planner.set_config(cfg);

  // Single noisy frame in a pinched corridor must NOT immediately trigger INFEASIBLE_STOP
  auto tight = make_curved_slices(gh, 0.155, 0.0, 0.18, false);
  const auto cor = tracker.update(20.0, true, 0.0, 0.0, 0.0, 0.155, tight.data(), tight.size(), 0.0, 0.45);
  double uc = 0.0, vc = 0.0;
  ground_to_pixel(gh, 0.30, 0.0, &uc, &vc);
  ConeTrajInput in;
  in.now_sec = 20.0;
  in.corridor = cor;
  in.odom_valid = true;
  in.odom_speed_mps = 0.45;
  in.nominal_speed_mps = 0.45;
  in.num_cones = 1U;
  in.cones[0] = {true, uc, vc, uc - 7.0, uc + 7.0};

  for (int k = 0; k < 3; ++k) {
    in.now_sec = 20.0 + 0.04 * k;
    auto d = planner.step(in);
    assert(d.phase != ConeTrajPhase::INFEASIBLE_STOP);
  }
  in.now_sec = 20.12;
  auto d4 = planner.step(in);
  assert(d4.phase == ConeTrajPhase::INFEASIBLE_STOP);

  // Micro-benchmark A: 200 worst-case infeasible/blocked iterations (all 4 speeds run)
  planner.reset();
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < 200; ++i) {
    auto c_i = tracker.update(30.0 + 0.04 * i, true, 0.01 * i, 0.0, 0.0, 0.155,
      tight.data(), tight.size(), 0.0, 0.45);
    in.now_sec = 30.0 + 0.04 * i;
    in.odom_x_m = 0.01 * i;
    in.corridor = c_i;
    (void)planner.step(in);
  }
  const auto t1 = std::chrono::steady_clock::now();
  const double ms_per_frame =
    std::chrono::duration<double, std::milli>(t1 - t0).count() / 200.0;
  std::cout << "[BENCH] worst-case full-lattice ms/frame = " << ms_per_frame << "\n";
  assert(ms_per_frame < 5.0);

  // Micro-benchmark B: 200 normal passable iterations (early-stop on v_hi)
  auto wide = make_curved_slices(gh, 0.155, 0.0, 0.24, false);
  double u_w = 0.0, v_w = 0.0;
  ground_to_pixel(gh, 0.35, 0.04, &u_w, &v_w);
  ConeTrajInput in_w;
  in_w.odom_valid = true;
  in_w.odom_speed_mps = 0.50;
  in_w.nominal_speed_mps = 0.50;
  in_w.num_cones = 1U;
  in_w.cones[0] = {true, u_w, v_w, u_w - 6.0, u_w + 6.0};
  const auto t2 = std::chrono::steady_clock::now();
  for (int i = 0; i < 200; ++i) {
    planner.reset();
    auto c_i = tracker.update(40.0 + 0.04 * i, true, 0.0, 0.0, 0.0, 0.155,
      wide.data(), wide.size(), 0.0, 0.50);
    in_w.now_sec = 40.0 + 0.04 * i;
    in_w.corridor = c_i;
    (void)planner.step(in_w);
  }
  const auto t3 = std::chrono::steady_clock::now();
  const double ms_feasible =
    std::chrono::duration<double, std::milli>(t3 - t2).count() / 200.0;
  std::cout << "[BENCH] normal early-stop ms/frame = " << ms_feasible << "\n";
  std::cout << "[PASS] test_multi_frame_blocked_confirm_and_performance\n";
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
  test_all_one_sided_sharp_curve_and_off_corridor_cone();
  test_multi_frame_blocked_confirm_and_performance();
  std::cout << "ALL 8 GROUND CONE TRAJ PLANNER TESTS PASSED.\n";
  return 0;
}
