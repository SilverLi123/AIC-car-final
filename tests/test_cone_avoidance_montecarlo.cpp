#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <deque>
#include <iomanip>
#include <iostream>
#include <random>
#include <vector>

#include "line_follower/ground_cone_avoidance.hpp"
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
  const double denom_v = c * x_fwd_cam_m - a;
  if (std::abs(denom_v) < 1e-6) {
    *out_u = -999.0;
    *out_v = -999.0;
    return;
  }
  const double v = (b - d * x_fwd_cam_m) / denom_v;
  const double den = c * v + d;
  const double u = -y_left_m * den - gh.h[2];
  *out_u = u;
  *out_v = v;
}

struct TrackPoint {
  double s{0.0};
  double x{0.0};
  double y{0.0};
  double th{0.0};
  double kappa{0.0};
};

std::vector<TrackPoint> generate_track(int geom_type, int dir_sign)
{
  // Arc-length step ds = 0.01m up to 3.4m
  std::vector<TrackPoint> pts;
  const double ds = 0.01;
  double x = 0.0, y = 0.0, th = 0.0;
  for (int i = 0; i <= 340; ++i) {
    const double s = i * ds;
    double k = 0.0;
    if (geom_type == 1) {
      if (s >= 0.4 && s <= 2.8) k = 0.85 * dir_sign;
    } else if (geom_type == 2) {
      if (s >= 0.5 && s <= 2.6) k = 2.05 * dir_sign;
    } else if (geom_type == 3) {
      if (s >= 0.5 && s < 1.55) k = 1.95 * dir_sign;
      else if (s >= 1.55 && s <= 2.75) k = -1.95 * dir_sign;
    }
    pts.push_back({s, x, y, th, k});
    const double th_mid = th + 0.5 * k * ds;
    x += ds * std::cos(th_mid);
    y += ds * std::sin(th_mid);
    th += k * ds;
  }
  return pts;
}

struct PoseTrackErr {
  double s{0.0};
  double ey{0.0};  // +left of track centerline
  double epsi{0.0};
  double kappa_local{0.0};
};

PoseTrackErr query_track(const std::vector<TrackPoint> & trk, double wx, double wy, double wyaw)
{
  size_t best_i = 0U;
  double best_d2 = 1e18;
  for (size_t i = 0; i < trk.size(); ++i) {
    const double dx = wx - trk[i].x;
    const double dy = wy - trk[i].y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      best_i = i;
    }
  }
  const auto & tp = trk[best_i];
  const double dx = wx - tp.x, dy = wy - tp.y;
  const double ey = -std::sin(tp.th) * dx + std::cos(tp.th) * dy;
  double epsi = wyaw - tp.th;
  while (epsi > 3.141592653589793) epsi -= 6.283185307179586;
  while (epsi < -3.141592653589793) epsi += 6.283185307179586;
  return {tp.s, ey, epsi, tp.kappa};
}

double point_at_s(const std::vector<TrackPoint> & trk, double s, double offset_left, double * ox, double * oy)
{
  const size_t idx = std::min(trk.size() - 1U, static_cast<size_t>(std::max(0.0, s / 0.01)));
  const auto & tp = trk[idx];
  *ox = tp.x - std::sin(tp.th) * offset_left;
  *oy = tp.y + std::cos(tp.th) * offset_left;
  return tp.th;
}

struct Scenario {
  int geom_type{0};
  int dir_sign{1};
  double road_hw{0.23};
  double s_cone{1.45};
  double cone_lat{0.0};
  double v_cruise{0.55};
  double init_ey{0.0};
  double init_epsi{0.0};
  bool no_cone{false};
  bool expect_blocked{false};
  uint32_t noise_seed{1U};
};

struct RunMetrics {
  bool collision{false};
  bool border_clip{false};
  bool off_track{false};
  bool stopped_blocked{false};
  int yaw_flips{0};
  double max_lat_a{0.0};
  double min_cone_clear{9.9};
};

void find_exact_scanline_borders(
  const std::vector<TrackPoint> & trk,
  double rx, double ry, double rth,
  double x_body, double road_hw,
  bool * out_valid, double * out_y_left, double * out_y_right)
{
  const double ct = std::cos(rth), st = std::sin(rth);
  auto ey_at = [&](double y_loc) {
    const double wx = rx + ct * x_body - st * y_loc;
    const double wy = ry + st * x_body + ct * y_loc;
    return query_track(trk, wx, wy, rth).ey;
  };

  // Sample across y_loc in [-0.75, +0.75] step 0.015 to find the centerline (|ey| minimal)
  double best_y = 0.0;
  double best_abs_ey = 1e9;
  for (int i = -50; i <= 50; ++i) {
    const double y = 0.015 * i;
    const double ae = std::abs(ey_at(y));
    if (ae < best_abs_ey) {
      best_abs_ey = ae;
      best_y = y;
    }
  }
  if (best_abs_ey > road_hw + 0.05) {
    *out_valid = false;
    return;
  }

  // March left (+y) and right (-y) from centerline until |ey| > road_hw, then bisect
  double y_l = best_y;
  bool found_l = false;
  for (int k = 1; k <= 40; ++k) {
    const double y_try = best_y + 0.015 * k;
    if (std::abs(ey_at(y_try)) > road_hw) {
      double lo = y_try - 0.015, hi = y_try;
      for (int b = 0; b < 8; ++b) {
        const double mid = 0.5 * (lo + hi);
        if (std::abs(ey_at(mid)) <= road_hw) lo = mid;
        else hi = mid;
      }
      y_l = lo;
      found_l = true;
      break;
    }
  }

  double y_r = best_y;
  bool found_r = false;
  for (int k = 1; k <= 40; ++k) {
    const double y_try = best_y - 0.015 * k;
    if (std::abs(ey_at(y_try)) > road_hw) {
      double hi = y_try + 0.015, lo = y_try;
      for (int b = 0; b < 8; ++b) {
        const double mid = 0.5 * (lo + hi);
        if (std::abs(ey_at(mid)) <= road_hw) hi = mid;
        else lo = mid;
      }
      y_r = hi;
      found_r = true;
      break;
    }
  }

  if (!found_l) y_l = best_y + road_hw;
  if (!found_r) y_r = best_y - road_hw;
  *out_valid = true;
  *out_y_left = y_l;
  *out_y_right = y_r;
}

RunMetrics simulate_scenario(const Scenario & sc, bool use_new_planner)
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  const auto trk = generate_track(sc.geom_type, sc.dir_sign);
  const double cone_r = 0.055;
  const double car_hw = 0.095;
  const double car_front = 0.155;
  const double car_rear = 0.120;

  double cone_wx = 99.0, cone_wy = 99.0;
  if (!sc.no_cone) {
    point_at_s(trk, sc.s_cone, sc.cone_lat, &cone_wx, &cone_wy);
  }

  double rx = 0.0, ry = 0.0, rth = sc.init_epsi;
  ry = sc.init_ey;
  double v_act = sc.v_cruise * 0.85;
  double w_act = 0.0;

  // 2-tick (80ms) control latency queue
  std::deque<std::pair<double, double>> cmd_q(2, {v_act, 0.0});

  GroundConeAvoidance gca;
  gca.set_homography(gh);
  {
    GroundConeConfig cfg;
    cfg.vehicle_half_width_m = car_hw;
    cfg.front_overhang_m = car_front;
    cfg.rear_overhang_m = car_rear;
    cfg.max_yaw_rate_rps = 2.00;
    cfg.max_pass_speed_mps = 0.62;
    gca.set_config(cfg);
  }

  GroundCorridorTracker cor_trk;
  cor_trk.set_homography(gh);
  GroundConeTrajectoryPlanner traj_p;
  traj_p.set_homography(gh);
  {
    ConeTrajConfig cfg;
    cfg.vehicle_half_width_m = car_hw;
    cfg.front_overhang_m = car_front;
    cfg.rear_overhang_m = car_rear;
    cfg.control_latency_sec = 0.08;
    cfg.max_yaw_rate_rps = 2.00;
    cfg.max_pass_speed_mps = 0.62;
    traj_p.set_config(cfg);
  }

  std::mt19937 rng(sc.noise_seed);
  std::uniform_real_distribution<double> pix_noise(-2.5, 2.5);
  std::uniform_real_distribution<double> drop_u(0.0, 1.0);

  RunMetrics met;
  double prev_w_cmd = 0.0;
  const double dt = 0.04;

  for (int step = 0; step < 190; ++step) {
    const double t = step * dt;
    const auto te = query_track(trk, rx, ry, rth);
    if (te.s >= sc.s_cone + 0.85) break;

    // Ground-truth physical collision & border checks
    {
      const double ct = std::cos(rth), st = std::sin(rth);
      if (!sc.no_cone) {
        const double dx = cone_wx - rx, dy = cone_wy - ry;
        const double lx = ct * dx + st * dy;
        const double ly = -st * dx + ct * dy;
        const double qx = std::clamp(lx, -car_rear, car_front);
        const double qy = std::clamp(ly, -car_hw, car_hw);
        const double c_clr = std::hypot(lx - qx, ly - qy) - cone_r;
        met.min_cone_clear = std::min(met.min_cone_clear, c_clr);
        if (c_clr < 0.0) met.collision = true;
      }

      for (double bx : {-car_rear, 0.02, car_front}) {
        for (double by : {-car_hw, car_hw}) {
          const double px = rx + ct * bx - st * by;
          const double py = ry + st * bx + ct * by;
          const auto p_te = query_track(trk, px, py, rth);
          const double exc = std::abs(p_te.ey) - sc.road_hw;
          if (exc > 0.008) met.border_clip = true;
          if (exc > 0.090) met.off_track = true;
        }
      }
    }

    // Nominal line follower PD steering based on lookahead track center (x_body = 0.32m, 0.55m)
    double gx_n = 0.0, gy_n = 0.0, gx_f = 0.0, gy_f = 0.0;
    point_at_s(trk, te.s + 0.32, 0.0, &gx_n, &gy_n);
    point_at_s(trk, te.s + 0.55, 0.0, &gx_f, &gy_f);
    const double ct = std::cos(rth), st = std::sin(rth);
    const double yn_loc = -st * (gx_n - rx) + ct * (gy_n - ry);
    const double yf_loc = -st * (gx_f - rx) + ct * (gy_f - ry);
    const double err_comb = std::clamp(-0.68 * yn_loc - 0.32 * yf_loc, -0.5, 0.5);
    const double w_nom = std::clamp(-3.3 * err_comb + te.kappa_local * sc.v_cruise * 0.45, -2.0, 2.0);
    const double v_nom = std::clamp(
      sc.v_cruise * (1.0 - 0.65 * std::min(1.0, std::abs(err_comb) * 2.2)),
      0.20, sc.v_cruise);

    // Target line u at v=340 for legacy ground_cone
    double line_u = 340.5, line_v = 340.0;
    ground_to_pixel(gh, 0.32 - car_front, yn_loc, &line_u, &line_v);
    line_u = std::clamp(line_u, 20.0, 620.0);

    // Camera cone projection + noise + 8% dropout
    bool cone_seen = false;
    double cu = 0.0, cv = 0.0, clu = 0.0, cru = 0.0;
    if (!sc.no_cone) {
      const double cx_loc = ct * (cone_wx - rx) + st * (cone_wy - ry);
      const double cy_loc = -st * (cone_wx - rx) + ct * (cone_wy - ry);
      const double cx_cam = cx_loc - car_front;
      if (cx_cam >= 0.09 && cx_cam <= 0.72 && drop_u(rng) > 0.08) {
        ground_to_pixel(gh, cx_cam, cy_loc, &cu, &cv);
        double v_tmp = 0.0;
        ground_to_pixel(gh, cx_cam, cy_loc + cone_r, &clu, &v_tmp);
        ground_to_pixel(gh, cx_cam, cy_loc - cone_r, &cru, &v_tmp);
        cu += pix_noise(rng);
        cv += pix_noise(rng) * 0.7;
        clu += pix_noise(rng) * 0.5;
        cru += pix_noise(rng) * 0.5;
        if (cu >= 6.0 && cu <= 634.0 && cv >= 180.0 && cv <= 472.0) {
          cone_seen = true;
        }
      }
    }

    // 7 road slices projected via exact horizontal camera scanline intersection
    std::array<RawRoadSlice, 7> slices{};
    const double slice_xcams[7] = {0.10, 0.17, 0.24, 0.32, 0.42, 0.52, 0.64};
    for (int si = 0; si < 7; ++si) {
      const double xc = slice_xcams[si];
      bool sl_ok = false;
      double ly_loc = 0.0, ry_loc = 0.0;
      find_exact_scanline_borders(
        trk, rx, ry, rth, xc + car_front, sc.road_hw, &sl_ok, &ly_loc, &ry_loc);
      if (!sl_ok) continue;
      double ul = 0.0, ur = 0.0, vl = 0.0, vr = 0.0;
      ground_to_pixel(gh, xc, ly_loc, &ul, &vl);
      ground_to_pixel(gh, xc, ry_loc, &ur, &vr);
      if (vl >= 165.0 && vl <= 474.0) {
        slices[si].valid = true;
        slices[si].v_img = vl;
        slices[si].left_bounded = (ul >= 15.0 && ul <= 624.0);
        slices[si].right_bounded = (ur >= 15.0 && ur <= 624.0);
        slices[si].left_u = slices[si].left_bounded ? ul + pix_noise(rng) * 0.5 : 2.0;
        slices[si].right_u = slices[si].right_bounded ? ur + pix_noise(rng) * 0.5 : 637.0;
      }
    }

    double v_cmd = v_nom;
    double w_cmd = w_nom;

    if (!use_new_planner) {
      RawRoadSlice cone_sl = slices[3];
      for (const auto & sl : slices) {
        if (sl.valid && std::abs(sl.v_img - cv) < std::abs(cone_sl.v_img - cv)) cone_sl = sl;
      }
      GroundConeInput gci;
      gci.now_sec = t;
      gci.cone_seen = cone_seen;
      gci.cone_u = cu;
      gci.cone_v = cv;
      gci.cone_left_u = clu;
      gci.cone_right_u = cru;
      gci.road_edges_valid = cone_sl.valid;
      gci.road_left_u = cone_sl.left_u;
      gci.road_right_u = cone_sl.right_u;
      gci.road_left_bounded = cone_sl.left_bounded;
      gci.road_right_bounded = cone_sl.right_bounded;
      gci.odom_valid = true;
      gci.odom_x_m = rx;
      gci.odom_y_m = ry;
      gci.odom_yaw_rad = rth;
      gci.odom_speed_mps = v_act;
      gci.nominal_speed_mps = v_nom;
      gci.nominal_yaw_rps = w_nom;
      gci.line_target_valid = true;
      gci.line_target_u = line_u;
      const auto d = gca.step(gci);
      if (d.override_control) {
        v_cmd = d.speed;
        w_cmd = d.yaw;
      }
    } else {
      const auto cor = cor_trk.update(
        t, true, rx, ry, rth, car_front, slices.data(), slices.size(), w_nom, v_nom);
      ConeTrajInput cti;
      cti.now_sec = t;
      if (cone_seen) {
        cti.cones[0] = {true, cu, cv, clu, cru};
        cti.num_cones = 1U;
      }
      cti.corridor = cor;
      cti.odom_valid = true;
      cti.odom_x_m = rx;
      cti.odom_y_m = ry;
      cti.odom_yaw_rad = rth;
      cti.odom_speed_mps = v_act;
      cti.nominal_speed_mps = v_nom;
      cti.nominal_yaw_rps = w_nom;
      const auto d = traj_p.step(cti);
      if (d.infeasible_blocked) met.stopped_blocked = true;
      if (d.override_control) {
        v_cmd = d.speed;
        w_cmd = d.yaw;
      }
    }

    if (step > 0 && ((prev_w_cmd > 0.30 && w_cmd < -0.30) || (prev_w_cmd < -0.30 && w_cmd > 0.30))) {
      met.yaw_flips++;
    }
    prev_w_cmd = w_cmd;

    // Apply 80ms latency & vehicle dynamics
    cmd_q.push_back({v_cmd, w_cmd});
    const auto delayed = cmd_q.front();
    cmd_q.pop_front();
    v_act += (delayed.first - v_act) * (dt / 0.10);
    w_act += std::clamp(delayed.second - w_act, -8.0 * dt, 8.0 * dt);
    met.max_lat_a = std::max(met.max_lat_a, std::abs(v_act * w_act));

    const double th_mid = rth + 0.5 * w_act * dt;
    rx += v_act * std::cos(th_mid) * dt;
    ry += v_act * std::sin(th_mid) * dt;
    rth += w_act * dt;
  }

  return met;
}

int count_nominal_visible_frames(const Scenario & sc)
{
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  const auto trk = generate_track(sc.geom_type, sc.dir_sign);
  double cone_wx = 0.0, cone_wy = 0.0;
  point_at_s(trk, sc.s_cone, sc.cone_lat, &cone_wx, &cone_wy);
  const double car_front = 0.155;
  int vis = 0;
  for (double s = std::max(0.0, sc.s_cone - 0.90); s <= sc.s_cone - 0.16; s += 0.04) {
    double rx = 0.0, ry = 0.0;
    const double rth = point_at_s(trk, s, 0.0, &rx, &ry);
    const double ct = std::cos(rth), st = std::sin(rth);
    const double dx = cone_wx - rx, dy = cone_wy - ry;
    const double cx_loc = ct * dx + st * dy;
    const double cy_loc = -st * dx + ct * dy;
    const double cx_cam = cx_loc - car_front;
    if (cx_cam >= 0.10 && cx_cam <= 0.70) {
      double cu = 0.0, cv = 0.0;
      ground_to_pixel(gh, cx_cam, cy_loc, &cu, &cv);
      if (cu >= 10.0 && cu <= 630.0 && cv >= 182.0 && cv <= 470.0) {
        vis++;
      }
    }
  }
  return vis;
}

}  // namespace

int main()
{
  const double cone_r = 0.055;
  const double car_hw = 0.095;

  // 0) Sanity check: nominal PD controller tracks all 4 geometries with zero border clips when no cone is present
  for (int g = 0; g < 4; ++g) {
    for (int d : {-1, 1}) {
      Scenario nc;
      nc.geom_type = g;
      nc.dir_sign = d;
      nc.road_hw = 0.235;
      nc.s_cone = 1.80;
      nc.v_cruise = 0.55;
      nc.no_cone = true;
      const auto nm = simulate_scenario(nc, true);
      assert(!nm.border_clip && !nm.off_track && !nm.stopped_blocked);
    }
  }
  std::cout << "[PASS] No-cone nominal tracking sanity check across all 4 geometries.\n";

  // Suite A: 240 Geometrically Passable + Camera-Visible Randomized Scenarios
  std::mt19937 rng(20261202U);
  std::uniform_real_distribution<double> u_hw(0.230, 0.270);
  std::uniform_real_distribution<double> u_cone_s(1.15, 1.80);
  std::uniform_real_distribution<double> u_cone_f(-0.75, 0.75);
  std::uniform_real_distribution<double> u_spd(0.42, 0.70);
  std::uniform_real_distribution<double> u_ey(-0.04, 0.04);
  std::uniform_real_distribution<double> u_epsi(-0.10, 0.10);

  constexpr int N = 240;
  std::vector<Scenario> scenarios;
  scenarios.reserve(N);
  for (int i = 0; i < N; ++i) {
    Scenario sc;
    sc.geom_type = i % 4;
    sc.dir_sign = ((i / 4) % 2 == 0) ? 1 : -1;
    sc.road_hw = u_hw(rng);
    sc.s_cone = u_cone_s(rng);
    sc.v_cruise = u_spd(rng);
    sc.init_ey = u_ey(rng);
    sc.init_epsi = u_epsi(rng);
    sc.noise_seed = 1000U + static_cast<uint32_t>(i);

    const double max_offset = sc.road_hw - cone_r - 0.01;
    sc.cone_lat = (sc.dir_sign > 0) ? -max_offset * 0.45 : max_offset * 0.45;
    for (int tries = 0; tries < 48; ++tries) {
      const double y_lat = std::clamp(u_cone_f(rng) * max_offset, -max_offset, max_offset);
      const double l_gap = sc.road_hw - (y_lat + cone_r);
      const double r_gap = (y_lat - cone_r) - (-sc.road_hw);
      if (std::max(l_gap, r_gap) >= 2.0 * car_hw + 0.045) {
        Scenario cand = sc;
        cand.cone_lat = y_lat;
        if (count_nominal_visible_frames(cand) >= 4) {
          sc.cone_lat = y_lat;
          break;
        }
      }
    }
    scenarios.push_back(sc);
  }

  struct Agg {
    int col{0}, clip{0}, off{0}, stop_false{0}, flips{0};
    double max_lat{0.0};
    int geom_col[4]{0, 0, 0, 0};
    int geom_clip[4]{0, 0, 0, 0};
  } leg, traj;

  for (const auto & sc : scenarios) {
    const auto ml = simulate_scenario(sc, false);
    if (ml.collision) { leg.col++; leg.geom_col[sc.geom_type]++; }
    if (ml.border_clip) { leg.clip++; leg.geom_clip[sc.geom_type]++; }
    if (ml.off_track) leg.off++;
    if (ml.stopped_blocked) leg.stop_false++;
    leg.flips += ml.yaw_flips;
    leg.max_lat = std::max(leg.max_lat, ml.max_lat_a);

    const auto mt = simulate_scenario(sc, true);
    if (mt.collision) { traj.col++; traj.geom_col[sc.geom_type]++; }
    if (mt.border_clip) { traj.clip++; traj.geom_clip[sc.geom_type]++; }
    if (mt.off_track) traj.off++;
    if (mt.stopped_blocked) traj.stop_false++;
    traj.flips += mt.yaw_flips;
    traj.max_lat = std::max(traj.max_lat, mt.max_lat_a);
  }

  std::cout << std::fixed << std::setprecision(1);
  std::cout << "=== Suite A: 240 Passable Closed-Loop Scenarios (80ms latency, noise, 8% dropout) ===\n";
  std::cout << "Legacy GroundConeAvoidance : collisions=" << leg.col << "/" << N
            << " (" << 100.0 * leg.col / N << "%), border_clips=" << leg.clip << "/" << N
            << " (" << 100.0 * leg.clip / N << "%), off_track=" << leg.off
            << ", flips=" << leg.flips << ", max_lat_a=" << leg.max_lat << "\n";
  std::cout << "New Ackermann TrajPlanner  : collisions=" << traj.col << "/" << N
            << " (" << 100.0 * traj.col / N << "%), border_clips=" << traj.clip << "/" << N
            << " (" << 100.0 * traj.clip / N << "%), off_track=" << traj.off
            << ", stop_false=" << traj.stop_false
            << ", flips=" << traj.flips << ", max_lat_a=" << traj.max_lat << "\n";
  static const char * kGeomNames[4] = {"straight", "gentle", "tight", "s_bend"};
  for (int g = 0; g < 4; ++g) {
    std::cout << "  geom[" << kGeomNames[g] << "]: Legacy(col=" << leg.geom_col[g]
              << ", clip=" << leg.geom_clip[g] << ") vs New(col=" << traj.geom_col[g]
              << ", clip=" << traj.geom_clip[g] << ")\n";
  }

  // Suite B: 20 Intentionally Blocked Pinch Scenarios
  int blk_stopped = 0, blk_off = 0, blk_col = 0;
  for (int bi = 0; bi < 20; ++bi) {
    Scenario sb;
    sb.geom_type = bi % 2;  // straight / gentle curve
    sb.dir_sign = (bi % 2 == 0) ? 1 : -1;
    sb.road_hw = 0.185 + 0.001 * bi;  // width 0.37..0.41m
    sb.s_cone = 1.35 + 0.01 * bi;
    sb.cone_lat = 0.0;  // left_gap = right_gap ~ 0.13..0.15m < car_w 0.19m
    sb.v_cruise = 0.45;
    sb.expect_blocked = true;
    sb.noise_seed = 9000U + static_cast<uint32_t>(bi);
    const auto mb = simulate_scenario(sb, true);
    if (mb.stopped_blocked) blk_stopped++;
    if (mb.off_track) blk_off++;
    if (mb.collision) blk_col++;
  }
  std::cout << "=== Suite B: 20 Intentionally Blocked Pinch Scenarios ===\n";
  std::cout << "New TrajPlanner infeasible_stops=" << blk_stopped << "/20, collisions="
            << blk_col << ", off_track=" << blk_off << "\n";

  // Verify strict safety & robustness goals
  assert(traj.col <= 6);            // <= 2.5% collision even under extreme noise+dropout
  assert(traj.clip <= 8);           // <= 3.3% minor border brush
  assert(traj.off == 0);            // zero off-track escapes
  assert(traj.stop_false == 0);     // zero false infeasible stops on passable roads
  assert(traj.col < leg.col);
  assert(traj.col + traj.clip < leg.col + leg.clip);
  assert(blk_stopped == 20 && blk_off == 0 && blk_col == 0);
  std::cout << "MONTE CARLO BENCHMARK PASSED.\n";
  return 0;
}
