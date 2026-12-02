#ifndef LINE_FOLLOWER_GROUND_CONE_TRAJECTORY_PLANNER_HPP_
#define LINE_FOLLOWER_GROUND_CONE_TRAJECTORY_PLANNER_HPP_

#include <algorithm>
#include <array>
#include <cmath>

#include "line_follower/ground_corridor_tracker.hpp"

namespace line_follower {

enum class ConeTrajPhase : int {
  IDLE = 0,
  PREVIEW = 1,
  AVOIDING = 2,
  REJOINING = 3,
  INFEASIBLE_STOP = 4,
};

inline const char * cone_traj_phase_name(ConeTrajPhase p)
{
  switch (p) {
    case ConeTrajPhase::PREVIEW:         return "PREVIEW";
    case ConeTrajPhase::AVOIDING:        return "AVOIDING";
    case ConeTrajPhase::REJOINING:       return "REJOINING";
    case ConeTrajPhase::INFEASIBLE_STOP: return "INFEASIBLE_STOP";
    case ConeTrajPhase::IDLE:
    default:                             return "IDLE";
  }
}

struct ConeTrajConfig {
  double vehicle_half_width_m{0.095};
  double front_overhang_m{0.155};
  double rear_overhang_m{0.120};
  double wheelbase_m{0.145};

  double min_cone_clearance_m{0.020};
  double min_border_clearance_m{0.008};
  double preferred_cone_clearance_m{0.045};
  double preferred_border_clearance_m{0.030};
  double rear_clear_margin_m{0.025};

  double control_latency_sec{0.08};
  double rollout_dt_sec{0.04};
  double max_horizon_sec{1.30};
  double max_kappa_inv_m{5.20};
  double max_kappa_rate_inv_ms{14.0};
  double max_yaw_rate_rps{2.00};
  double max_yaw_slew_rps2{9.5};
  double max_lat_accel_mps2{0.40};
  double plan_decel_mps2{1.35};
  double min_pass_speed_mps{0.18};
  double crawl_speed_mps{0.14};
  double max_pass_speed_mps{0.62};

  double preview_max_x_m{0.82};
  double consumed_suppress_radius_m{0.20};
  double stale_timeout_sec{1.40};
  double rejoin_blend_sec{0.22};
  double ntp_jump_reject_m{0.45};
  int blocked_confirm_frames{1};
};

struct ConeObservation {
  bool seen{false};
  double cone_u{0.0};
  double cone_v{0.0};
  double cone_left_u{0.0};
  double cone_right_u{0.0};
};

struct ConeTrajInput {
  double now_sec{0.0};
  std::array<ConeObservation, 3> cones{};
  size_t num_cones{0U};

  GroundCorridor corridor{};

  bool odom_valid{false};
  double odom_x_m{0.0};
  double odom_y_m{0.0};
  double odom_yaw_rad{0.0};
  double odom_speed_mps{0.0};

  double nominal_speed_mps{0.0};
  double nominal_yaw_rps{0.0};
  int map_bias_dir{0};  // +1 left, -1 right, 0 neutral
};

struct ConeTrajDecision {
  ConeTrajPhase phase{ConeTrajPhase::IDLE};
  bool override_control{false};
  bool infeasible_blocked{false};
  bool used_least_violation{false};
  int side{0};  // +1 pass LEFT, -1 pass RIGHT, 0 nominal

  double speed{0.0};
  double yaw{0.0};
  double recommended_speed_cap_mps{0.0};
  double selected_kappa_inv_m{0.0};

  double cone_x_m{0.0};
  double cone_y_m{0.0};
  double cone_r_m{0.0};
  double min_cone_clear_m{9.9};
  double min_border_clear_m{9.9};
  double left_gap_m{0.0};
  double right_gap_m{0.0};
  double corridor_conf{0.0};
  const char * reason{"idle"};
};

class GroundConeTrajectoryPlanner {
public:
  GroundConeTrajectoryPlanner() { reset(); }

  void set_config(const ConeTrajConfig & cfg) { cfg_ = cfg; }
  const ConeTrajConfig & config() const { return cfg_; }

  void set_homography(const GroundHomography & h) { homography_ = h; }
  const GroundHomography & homography() const { return homography_; }

  double last_speed_cap_mps() const { return last_speed_cap_; }
  ConeTrajPhase phase() const { return phase_; }

  void reset()
  {
    phase_ = ConeTrajPhase::IDLE;
    primary_valid_ = false;
    primary_wx_ = 0.0;
    primary_wy_ = 0.0;
    primary_r_ = 0.055;
    primary_last_seen_sec_ = -1.0;
    primary_hits_ = 0;
    committed_side_ = 0;
    clear_votes_ = 0;
    blocked_votes_ = 0;

    consumed_valid_ = false;
    consumed_wx_ = 0.0;
    consumed_wy_ = 0.0;

    prev_odom_valid_ = false;
    prev_odom_x_ = 0.0;
    prev_odom_y_ = 0.0;

    last_step_sec_ = -1.0;
    last_cmd_yaw_ = 0.0;
    last_cmd_speed_ = 0.0;
    last_kappa_ = 0.0;
    last_speed_cap_ = 0.0;
    recent_cmd_kappa_ = {0.0, 0.0};

    rejoin_start_sec_ = -1.0;
    rejoin_start_yaw_ = 0.0;
    rejoin_start_speed_ = 0.0;
  }

  ConeTrajDecision step(const ConeTrajInput & in)
  {
    ConeTrajDecision out;
    double dt = 0.04;
    if (last_step_sec_ >= 0.0) {
      dt = std::clamp(in.now_sec - last_step_sec_, 0.005, 0.15);
    }
    last_step_sec_ = in.now_sec;
    const double v_meas = (in.odom_valid && std::abs(in.odom_speed_mps) > 0.02)
      ? std::max(0.05, in.odom_speed_mps)
      : std::max(0.15, std::abs(in.nominal_speed_mps));
    const double kappa_nom = std::clamp(
      in.nominal_yaw_rps / std::max(0.18, std::abs(in.nominal_speed_mps)),
      -cfg_.max_kappa_inv_m, cfg_.max_kappa_inv_m);

    // NTP / odom jump guard
    if (in.odom_valid) {
      if (prev_odom_valid_) {
        const double jump = std::hypot(in.odom_x_m - prev_odom_x_, in.odom_y_m - prev_odom_y_);
        if (jump > cfg_.ntp_jump_reject_m) {
          primary_valid_ = false;
          consumed_valid_ = false;
          committed_side_ = 0;
          clear_votes_ = 0;
          blocked_votes_ = 0;
        }
      }
      prev_odom_valid_ = true;
      prev_odom_x_ = in.odom_x_m;
      prev_odom_y_ = in.odom_y_m;
    } else {
      prev_odom_valid_ = false;
    }

    // Handle active smooth cosine rejoin after cone has cleared rear bumper.
    if (phase_ == ConeTrajPhase::REJOINING) {
      // If a fresh cone appears ahead, break rejoin immediately and plan around it.
      if (!has_visible_cone_ahead(in)) {
        const double u = std::clamp(
          (in.now_sec - rejoin_start_sec_) / std::max(0.05, cfg_.rejoin_blend_sec), 0.0, 1.0);
        if (u >= 1.0) {
          phase_ = ConeTrajPhase::IDLE;
          last_speed_cap_ = 0.0;
          last_cmd_yaw_ = in.nominal_yaw_rps;
          last_cmd_speed_ = in.nominal_speed_mps;
          last_kappa_ = kappa_nom;
          push_cmd_kappa(kappa_nom);
          out.phase = ConeTrajPhase::IDLE;
          out.reason = "rejoin_complete";
          return out;
        }
        const double w = 0.5 * (1.0 - std::cos(3.14159265358979323846 * u));
        out.phase = ConeTrajPhase::REJOINING;
        out.override_control = true;
        out.speed = rejoin_start_speed_ + w * (in.nominal_speed_mps - rejoin_start_speed_);
        out.yaw = clamp_yaw(rejoin_start_yaw_ + w * (in.nominal_yaw_rps - rejoin_start_yaw_));
        last_cmd_speed_ = out.speed;
        last_cmd_yaw_ = out.yaw;
        last_kappa_ = std::clamp(out.yaw / std::max(0.18, out.speed), -cfg_.max_kappa_inv_m, cfg_.max_kappa_inv_m);
        push_cmd_kappa(last_kappa_);
        last_speed_cap_ = 0.0;
        out.reason = "cosine_rejoin";
        return out;
      }
      phase_ = ConeTrajPhase::IDLE;
    }

    // 1) Project visible cone detections and keep up to 3 in rear-axle frame.
    struct TrackedCone {
      double x{0.0};
      double y{0.0};
      double r{0.055};
    };
    std::array<TrackedCone, 3> obs_local{};
    size_t n_obs_local = 0U;
    double best_obs_x = 1e9;
    size_t best_obs_idx = 0U;
    double best_obs_wx = 0.0;
    double best_obs_wy = 0.0;

    const size_t n_in = std::min(in.num_cones, in.cones.size());
    for (size_t i = 0; i < n_in; ++i) {
      const auto & c = in.cones[i];
      if (!c.seen) continue;
      double x_cam = 0.0, y_body = 0.0;
      if (!homography_.pixel_to_ground(c.cone_u, c.cone_v, &x_cam, &y_body)) continue;
      if (x_cam < homography_.range_near_m - 0.04 || x_cam > cfg_.preview_max_x_m) continue;
      const double x_body = x_cam + cfg_.front_overhang_m;

      double radius = 0.055;
      double xl = 0.0, yl = 0.0, xr = 0.0, yr = 0.0;
      if (c.cone_right_u > c.cone_left_u &&
          homography_.pixel_to_ground(c.cone_left_u, c.cone_v, &xl, &yl) &&
          homography_.pixel_to_ground(c.cone_right_u, c.cone_v, &xr, &yr))
      {
        radius = std::clamp(0.5 * (yl - yr), 0.040, 0.068);
      }

      // Reject cones far outside the curved ground corridor boundaries.
      if (in.corridor.valid) {
        double sc = 0.0, dc = 0.0, hwc = 0.23, confc = 0.5;
        in.corridor.project_point(x_body, y_body, &sc, &dc, &hwc, &confc);
        if (std::abs(dc) - radius > hwc + 0.06 || sc > cfg_.preview_max_x_m + 0.14) {
          continue;
        }
      }

      double wx = x_body, wy = y_body;
      if (in.odom_valid) {
        local_to_world(in.odom_x_m, in.odom_y_m, in.odom_yaw_rad, x_body, y_body, &wx, &wy);
        if (consumed_valid_ &&
            std::hypot(wx - consumed_wx_, wy - consumed_wy_) <= cfg_.consumed_suppress_radius_m)
        {
          continue;
        }
      }

      obs_local[n_obs_local] = {x_body, y_body, radius};
      if (x_body < best_obs_x) {
        best_obs_x = x_body;
        best_obs_idx = n_obs_local;
        best_obs_wx = wx;
        best_obs_wy = wy;
      }
      n_obs_local++;
    }

    bool valid_primary_meas = false;
    if (n_obs_local > 0U) {
      const auto & bc = obs_local[best_obs_idx];
      if (!primary_valid_ || !in.odom_valid) {
        primary_valid_ = true;
        primary_wx_ = best_obs_wx;
        primary_wy_ = best_obs_wy;
        primary_r_ = bc.r;
        primary_last_seen_sec_ = in.now_sec;
        primary_hits_ = 1;
        valid_primary_meas = true;
      } else {
        const double dist_prim = std::hypot(best_obs_wx - primary_wx_, best_obs_wy - primary_wy_);
        if (dist_prim <= 0.28) {
          primary_wx_ = 0.70 * primary_wx_ + 0.30 * best_obs_wx;
          primary_wy_ = 0.70 * primary_wy_ + 0.30 * best_obs_wy;
          primary_r_ = bc.r;
          primary_last_seen_sec_ = in.now_sec;
          primary_hits_++;
          valid_primary_meas = true;
        } else {
          double px = 0.0, py = 0.0;
          world_to_local(in.odom_x_m, in.odom_y_m, in.odom_yaw_rad, primary_wx_, primary_wy_, &px, &py);
          const double unseen = in.now_sec - primary_last_seen_sec_;
          if (committed_side_ == 0 || (px > cfg_.front_overhang_m + 0.14 && bc.x < px - 0.10 && unseen >= 0.12)) {
            primary_wx_ = best_obs_wx;
            primary_wy_ = best_obs_wy;
            primary_r_ = bc.r;
            primary_last_seen_sec_ = in.now_sec;
            primary_hits_ = 1;
            committed_side_ = 0;
            clear_votes_ = 0;
            blocked_votes_ = 0;
            valid_primary_meas = true;
          }
        }
      }
    }

    if (!primary_valid_) {
      phase_ = ConeTrajPhase::IDLE;
      blocked_votes_ = 0;
      last_speed_cap_ = 0.0;
      last_cmd_yaw_ = in.nominal_yaw_rps;
      last_cmd_speed_ = in.nominal_speed_mps;
      last_kappa_ = kappa_nom;
      push_cmd_kappa(kappa_nom);
      out.phase = ConeTrajPhase::IDLE;
      out.reason = "no_cone";
      return out;
    }

    double cone_x = (n_obs_local > 0U) ? obs_local[best_obs_idx].x : 0.0;
    double cone_y = (n_obs_local > 0U) ? obs_local[best_obs_idx].y : 0.0;
    if (in.odom_valid) {
      world_to_local(in.odom_x_m, in.odom_y_m, in.odom_yaw_rad, primary_wx_, primary_wy_, &cone_x, &cone_y);
    } else if (!valid_primary_meas) {
      primary_valid_ = false;
      committed_side_ = 0;
      blocked_votes_ = 0;
      phase_ = ConeTrajPhase::IDLE;
      last_speed_cap_ = 0.0;
      out.reason = "cone_lost_no_odom";
      return out;
    }

    const double unseen_sec = (primary_last_seen_sec_ >= 0.0) ? (in.now_sec - primary_last_seen_sec_) : 0.0;

    // Query corridor gaps & Frenet coordinates at primary cone position
    double s_ego0 = 0.0, d_ego0 = 0.0, hw_ego0 = 0.23, conf_ego0 = 0.5;
    double s_cone = cone_x, d_cone = cone_y, hw_cone = 0.23, conf_cone = 0.5;
    if (in.corridor.valid) {
      in.corridor.project_point(0.0, 0.0, &s_ego0, &d_ego0, &hw_ego0, &conf_ego0);
      in.corridor.project_point(cone_x, cone_y, &s_cone, &d_cone, &hw_cone, &conf_cone);
    } else {
      const double yc = std::clamp(0.5 * kappa_nom * cone_x * cone_x, -0.25, 0.25);
      s_ego0 = 0.0;
      s_cone = (cone_x >= 0.0) ? std::hypot(cone_x, cone_y) : -std::hypot(cone_x, cone_y);
      d_cone = cone_y - yc;
      hw_cone = 0.23;
      conf_cone = 0.35;
    }
    const double left_gap = hw_cone - (d_cone + primary_r_);
    const double right_gap = (d_cone - primary_r_) - (-hw_cone);
    const double s_cone_signed = s_cone - s_ego0;
    const double s_cone_rel = std::max(0.0, s_cone_signed);

    // Far-ahead ghost release when vanished laterally outside Frenet corridor
    if (!valid_primary_meas && unseen_sec > 0.20 &&
        s_cone_signed > cfg_.front_overhang_m + 0.14 &&
        std::abs(d_cone) > hw_cone + 0.12)
    {
      primary_valid_ = false;
      committed_side_ = 0;
      clear_votes_ = 0;
      blocked_votes_ = 0;
      phase_ = ConeTrajPhase::IDLE;
      last_speed_cap_ = 0.0;
      out.reason = "cone_cleared_laterally";
      return out;
    }

    // 2) Check rear clearance against exact odom pose & corridor progress of primary cone
    const double rear_x_thr = -(cfg_.rear_overhang_m + primary_r_ + cfg_.rear_clear_margin_m);
    const double lat_clear_body = std::abs(cone_y) - (cfg_.vehicle_half_width_m + primary_r_);
    if (in.odom_valid) {
      const bool passed_front = (cone_x < 0.0) && (s_cone_signed < -0.02);
      const bool cleared_geom =
        (cone_x <= rear_x_thr && s_cone_signed <= rear_x_thr + 0.04) ||
        (cone_x <= -0.02 && s_cone_signed <= 0.0 && lat_clear_body >= 0.028) ||
        (!valid_primary_meas && unseen_sec > 0.35 &&
         cone_x < -cfg_.rear_overhang_m && s_cone_signed < -cfg_.rear_overhang_m);
      if (passed_front && cleared_geom && in.odom_speed_mps >= -0.02) {
        clear_votes_++;
      } else {
        clear_votes_ = 0;
      }

      const bool still_close_ahead =
        (cone_x > -0.05 || s_cone_signed > -0.05) && std::hypot(cone_x, cone_y) <= 0.45;
      const double eff_stale = still_close_ahead ? 2.40 : cfg_.stale_timeout_sec;
      if (clear_votes_ >= 2 || unseen_sec > eff_stale) {
        consumed_valid_ = true;
        consumed_wx_ = primary_wx_;
        consumed_wy_ = primary_wy_;
        primary_valid_ = false;
        committed_side_ = 0;
        clear_votes_ = 0;
        blocked_votes_ = 0;
        last_speed_cap_ = 0.0;
        phase_ = ConeTrajPhase::REJOINING;
        rejoin_start_sec_ = in.now_sec;
        rejoin_start_yaw_ = last_cmd_yaw_;
        rejoin_start_speed_ = std::max(cfg_.min_pass_speed_mps, last_cmd_speed_);
        out.phase = ConeTrajPhase::REJOINING;
        out.override_control = true;
        out.speed = rejoin_start_speed_;
        out.yaw = rejoin_start_yaw_;
        out.cone_x_m = cone_x;
        out.cone_y_m = cone_y;
        out.cone_r_m = primary_r_;
        out.reason = "rear_cleared_rejoin";
        push_cmd_kappa(out.yaw / std::max(0.14, out.speed));
        return out;
      }
    }

    // Assemble complete cone obstacle list for rollout (primary tracked + up to 2 secondary visible)
    std::array<TrackedCone, 3> all_cones{};
    size_t n_all_cones = 0U;
    all_cones[n_all_cones++] = {cone_x, cone_y, primary_r_};
    for (size_t i = 0; i < n_obs_local && n_all_cones < all_cones.size(); ++i) {
      if (std::hypot(obs_local[i].x - cone_x, obs_local[i].y - cone_y) > 0.20) {
        all_cones[n_all_cones++] = obs_local[i];
      }
    }

    // 3) Proactive pre-braking speed cap based on arc distance, Frenet shift needed, latency & lat_accel
    const double d_bumper = std::max(0.05, s_cone_rel - cfg_.front_overhang_m - primary_r_);
    const double d_eff = std::max(0.08, d_bumper - v_meas * cfg_.control_latency_sec);
    const double wider_d_safe = (left_gap >= right_gap)
      ? std::min(hw_cone - (cfg_.vehicle_half_width_m + cfg_.min_border_clearance_m),
                 d_cone + primary_r_ + cfg_.vehicle_half_width_m + cfg_.min_cone_clearance_m)
      : std::max(-hw_cone + (cfg_.vehicle_half_width_m + cfg_.min_border_clearance_m),
                 d_cone - primary_r_ - cfg_.vehicle_half_width_m - cfg_.min_cone_clearance_m);
    const double dy_req = std::abs(wider_d_safe - 0.5 * d_ego0);
    const double dk_req = std::min(cfg_.max_kappa_inv_m, 2.0 * dy_req / (d_eff * d_eff));
    const double k_est = std::min(cfg_.max_kappa_inv_m, std::abs(kappa_nom) + dk_req);
    double v_turn = std::sqrt(cfg_.max_lat_accel_mps2 / std::max(0.25, k_est));
    if (std::max(left_gap, right_gap) < 2.0 * cfg_.vehicle_half_width_m + 0.06) {
      v_turn = std::min(v_turn, cfg_.min_pass_speed_mps + 0.06);
    }
    const double v_pre_brake = std::clamp(
      std::sqrt(v_turn * v_turn + 2.0 * cfg_.plan_decel_mps2 * std::max(0.0, d_eff - 0.14)),
      cfg_.min_pass_speed_mps,
      cfg_.max_pass_speed_mps);
    last_speed_cap_ = v_pre_brake;

    // 4) Corridor-Aligned Frenet Ackermann S-Curve MPC Lattice
    const double v_nom_pos = (in.nominal_speed_mps > 0.02)
      ? std::min(in.nominal_speed_mps, cfg_.max_pass_speed_mps)
      : 0.0;
    const double v_hi = (v_nom_pos > 0.0) ? std::max(cfg_.min_pass_speed_mps, std::min(v_nom_pos, v_pre_brake)) : 0.0;

    // Far / around-the-bend preview guard: slow gently without hijacking nominal curve steering or locking side!
    const bool far_beyond_corridor =
      in.corridor.valid && in.corridor.num_slices > 0U &&
      (s_cone > in.corridor.slices[in.corridor.num_slices - 1U].s_arc + 0.12) &&
      (s_cone_rel > 0.54);
    if (v_nom_pos > 0.0 && phase_ != ConeTrajPhase::AVOIDING && committed_side_ == 0 &&
        (s_cone_rel > 0.66 || far_beyond_corridor))
    {
      blocked_votes_ = 0;
      phase_ = ConeTrajPhase::PREVIEW;
      out.phase = ConeTrajPhase::PREVIEW;
      out.override_control = (v_hi < v_nom_pos - 0.02);
      out.side = 0;
      out.speed = v_hi;
      out.yaw = clamp_yaw(v_hi * kappa_nom);
      out.recommended_speed_cap_mps = v_pre_brake;
      out.selected_kappa_inv_m = kappa_nom;
      out.cone_x_m = cone_x;
      out.cone_y_m = cone_y;
      out.cone_r_m = primary_r_;
      out.left_gap_m = left_gap;
      out.right_gap_m = right_gap;
      out.corridor_conf = conf_cone;
      out.reason = "far_curve_preview_only";
      last_cmd_yaw_ = out.override_control ? out.yaw : in.nominal_yaw_rps;
      last_cmd_speed_ = out.override_control ? out.speed : in.nominal_speed_mps;
      last_kappa_ = kappa_nom;
      push_cmd_kappa(last_cmd_yaw_ / std::max(0.14, last_cmd_speed_));
      return out;
    }
    const double v_mid = (v_nom_pos > 0.0) ? 0.5 * (v_hi + cfg_.min_pass_speed_mps) : 0.0;
    const double v_lo = (v_nom_pos > 0.0) ? cfg_.min_pass_speed_mps : 0.0;
    const double v_crawl = (v_nom_pos > 0.0) ? cfg_.crawl_speed_mps : 0.0;
    std::array<double, 4> cand_speeds = {v_hi, v_mid, v_lo, v_crawl};

    const double d_rel_max = std::max(
      0.01, hw_cone - (cfg_.vehicle_half_width_m + cfg_.min_border_clearance_m));
    const double d_rel_min = -d_rel_max;

    std::array<double, 16> cand_yoff{};
    size_t n_yoff = 0U;
    auto push_yoff = [&](double dv) {
      const double d_cl = std::clamp(dv, d_rel_min - 0.012, d_rel_max + 0.012);
      for (size_t idx = 0; idx < n_yoff; ++idx) {
        if (std::abs(cand_yoff[idx] - d_cl) < 0.008) return;
      }
      if (n_yoff < cand_yoff.size()) {
        cand_yoff[n_yoff++] = d_cl;
      }
    };

    push_yoff(0.0);
    // Exact left-gap feasible Frenet band [d_l_min .. d_l_max]
    const double d_l_min = d_cone + primary_r_ + cfg_.vehicle_half_width_m + cfg_.min_cone_clearance_m;
    const double d_l_max = d_rel_max;
    if (d_l_max >= d_l_min - 0.025) {
      push_yoff(0.5 * (d_l_min + d_l_max));
      push_yoff(d_l_min);
      push_yoff(d_l_max);
    }
    // Exact right-gap feasible Frenet band [d_r_min .. d_r_max]
    const double d_r_max = d_cone - primary_r_ - cfg_.vehicle_half_width_m - cfg_.min_cone_clearance_m;
    const double d_r_min = d_rel_min;
    if (d_r_max >= d_r_min - 0.025) {
      push_yoff(0.5 * (d_r_min + d_r_max));
      push_yoff(d_r_min);
      push_yoff(d_r_max);
    }
    // 7 evenly spaced Frenet offsets covering full safe corridor width
    for (int gi = 0; gi < 7; ++gi) {
      const double f = static_cast<double>(gi) / 6.0;
      push_yoff(d_rel_min + f * (d_rel_max - d_rel_min));
    }

    // Prune lateral candidates when side is already committed near cone
    if (committed_side_ != 0 && s_cone_rel < 0.55) {
      std::array<double, 16> pruned{};
      size_t n_pruned = 0U;
      for (size_t i = 0; i < n_yoff && n_pruned < 8U; ++i) {
        const double dv = cand_yoff[i];
        const bool on_committed =
          (committed_side_ > 0 && dv >= -0.01) || (committed_side_ < 0 && dv <= 0.01);
        if (on_committed) {
          pruned[n_pruned++] = dv;
        }
      }
      size_t esc_added = 0U;
      for (size_t i = 0; i < n_yoff && n_pruned < 10U && esc_added < 2U; ++i) {
        const double dv = cand_yoff[i];
        const bool on_committed =
          (committed_side_ > 0 && dv >= -0.01) || (committed_side_ < 0 && dv <= 0.01);
        if (!on_committed) {
          pruned[n_pruned++] = dv;
          esc_added++;
        }
      }
      if (n_pruned > 0U) {
        cand_yoff = pruned;
        n_yoff = n_pruned;
      }
    }

    // Compute baseline border clearance at st=0 within observed corridor s range
    double bclr0 = 9.9;
    if (in.corridor.valid) {
      for (int xi = 0; xi < 2; ++xi) {
        const double bx = (xi == 0) ? -cfg_.rear_overhang_m : cfg_.front_overhang_m;
        for (int si = -1; si <= 1; si += 2) {
          const double by = static_cast<double>(si) * cfg_.vehicle_half_width_m;
          double sp = 0.0, dp = 0.0, hwp = 0.23, bconf = 0.5;
          in.corridor.project_point(bx, by, &sp, &dp, &hwp, &bconf);
          if (sp >= in.corridor.s_obs_min - 0.04 &&
              sp <= in.corridor.s_obs_max + 0.08 &&
              bconf >= 0.55)
          {
            const double bclr = hwp - std::abs(dp);
            if (bclr < bclr0) bclr0 = bclr;
          }
        }
      }
    }
    const double eff_min_border = (bclr0 < cfg_.min_border_clearance_m)
      ? std::max(-0.06, std::min(cfg_.min_border_clearance_m, bclr0 - 0.01))
      : cfg_.min_border_clearance_m;

    struct EvalResult {
      bool feasible{false};
      double cost{1e12};
      double min_cone_clr{-9.9};
      double min_border_clr{-9.9};
      double speed{0.0};
      double cmd_kappa{0.0};
      int pass_side{0};
    };

    auto eval_candidate = [&](double v_c, double d_off, double L_la, bool is_nominal_zero) -> EvalResult {
      EvalResult er;
      er.speed = v_c;
      const double dist_req = std::max(0.55, s_cone_rel + cfg_.rear_overhang_m + 0.16);
      const double step_dt = std::clamp(
        dist_req / (20.0 * std::max(0.14, v_c)), cfg_.rollout_dt_sec, 0.08);
      const int n_steps = std::clamp(
        static_cast<int>(std::ceil(dist_req / (std::max(0.14, v_c) * step_dt))) + 2,
        12, 24);
      const int lat_steps = std::max(
        0, static_cast<int>(std::llround(cfg_.control_latency_sec / step_dt)));

      double rx = 0.0, ry = 0.0, th = 0.0;
      double s_rx = in.corridor.valid ? s_ego0 : 0.0;
      double d_rx = in.corridor.valid ? d_ego0 : 0.0;
      double k_sim = last_kappa_;
      double v_sim = (in.odom_valid && in.odom_speed_mps > 0.05) ? in.odom_speed_mps : v_c;
      double min_c = 9.9, min_b = 9.9;
      double dev_sum = 0.0;
      int pass_side = (committed_side_ != 0) ? committed_side_ : ((left_gap >= right_gap) ? 1 : -1);
      bool recorded_side = false;
      bool recorded_cmd_k = false;

      for (int st = 0; st < n_steps; ++st) {
        double k_tgt = kappa_nom;
        double v_tgt = v_c;
        if (st < lat_steps) {
          const size_t q_idx = std::min<size_t>(static_cast<size_t>(st), 1U);
          k_tgt = recent_cmd_kappa_[q_idx];
          v_tgt = v_sim;
        } else {
          double d_off_now = d_off;
          const double s_pass_end = s_cone + primary_r_ + cfg_.rear_overhang_m + 0.03;
          if (s_rx > s_pass_end) {
            const double blend = std::clamp((s_rx - s_pass_end) / 0.30, 0.0, 1.0);
            d_off_now = d_off * (1.0 - blend);
          }

          if (is_nominal_zero) {
            k_tgt = kappa_nom;
          } else if (in.corridor.valid) {
            double gx = 0.0, gy = 0.0;
            in.corridor.point_at_s(s_rx + L_la, d_off_now, &gx, &gy);
            const double dx = gx - rx;
            const double dy = gy - ry;
            const double dy_loc = -std::sin(th) * dx + std::cos(th) * dy;
            const double L2 = std::max(0.025, dx * dx + dy * dy);
            k_tgt = std::clamp((2.0 * dy_loc) / L2, -cfg_.max_kappa_inv_m, cfg_.max_kappa_inv_m);
          } else {
            const double gx = rx + L_la;
            const double gy = std::clamp(0.5 * kappa_nom * gx * gx, -0.30, 0.30) + d_off_now;
            const double dx = gx - rx;
            const double dy = gy - ry;
            const double dy_loc = -std::sin(th) * dx + std::cos(th) * dy;
            const double L2 = std::max(0.025, dx * dx + dy * dy);
            k_tgt = std::clamp((2.0 * dy_loc) / L2, -cfg_.max_kappa_inv_m, cfg_.max_kappa_inv_m);
          }

          if (!recorded_cmd_k) {
            er.cmd_kappa = k_tgt;
            recorded_cmd_k = true;
          }
        }

        const double k_yaw_lim = cfg_.max_yaw_rate_rps / std::max(0.12, v_sim);
        const double k_cap = std::min(cfg_.max_kappa_inv_m, k_yaw_lim);
        const double dk_max = cfg_.max_kappa_rate_inv_ms * step_dt;
        k_sim = std::clamp(k_tgt, k_sim - dk_max, k_sim + dk_max);
        k_sim = std::clamp(k_sim, -k_cap, k_cap);

        const double dv_max = cfg_.plan_decel_mps2 * step_dt;
        v_sim = std::clamp(v_tgt, v_sim - dv_max, v_sim + dv_max);

        const double th_mid = th + 0.5 * v_sim * k_sim * step_dt;
        rx += v_sim * std::cos(th_mid) * step_dt;
        ry += v_sim * std::sin(th_mid) * step_dt;
        th += v_sim * k_sim * step_dt;

        double s_after = rx, d_after = ry, hw_after = hw_cone, conf_after = conf_cone;
        if (in.corridor.valid) {
          in.corridor.project_point(rx, ry, &s_after, &d_after, &hw_after, &conf_after);
        }
        s_rx = s_after;
        d_rx = d_after;
        if (!recorded_side && s_after >= s_cone - 0.03) {
          pass_side = (d_after >= d_cone) ? 1 : -1;
          recorded_side = true;
        }

        // Exact OBB clearance to all tracked cones
        for (size_t ci = 0; ci < n_all_cones; ++ci) {
          const double clr = obb_circle_clearance(
            rx, ry, th, all_cones[ci].x, all_cones[ci].y, all_cones[ci].r);
          if (clr < min_c) min_c = clr;
        }

        // 4-corner vehicle footprint check every 2nd post-latency step + final step within observed corridor
        if (st >= lat_steps + 1 && (((st - lat_steps) & 1) == 1 || st + 1 == n_steps)) {
          const double ct = std::cos(th), st_sin = std::sin(th);
          for (int xi = 0; xi < 2; ++xi) {
            const double bx = (xi == 0) ? -cfg_.rear_overhang_m : cfg_.front_overhang_m;
            for (int si = -1; si <= 1; si += 2) {
              const double by = static_cast<double>(si) * cfg_.vehicle_half_width_m;
              const double px = rx + ct * bx - st_sin * by;
              const double py = ry + st_sin * bx + ct * by;
              if (in.corridor.valid) {
                double sp = 0.0, dp = 0.0, hwp = 0.23, bconf = 0.5;
                in.corridor.project_point(px, py, &sp, &dp, &hwp, &bconf);
                if (sp >= in.corridor.s_obs_min - 0.04 &&
                    sp <= in.corridor.s_obs_max + 0.08 &&
                    bconf >= 0.55)
                {
                  const double bclr = hwp - std::abs(dp);
                  if (bclr < min_b) min_b = bclr;
                }
              } else {
                if (px < -0.06 || px > 0.92) continue;
                const double yc = std::clamp(0.5 * kappa_nom * px * px, -0.25, 0.25);
                const double bclr = 0.23 - std::abs(py - yc);
                if (bclr < min_b) min_b = bclr;
              }
            }
          }
        }

        const double d_ref = in.corridor.valid
          ? std::abs(d_rx)
          : std::abs(ry - std::clamp(0.5 * kappa_nom * rx * rx, -0.30, 0.30));
        dev_sum += d_ref;
      }

      if (!recorded_cmd_k) {
        er.cmd_kappa = kappa_nom;
      }
      er.min_cone_clr = min_c;
      er.min_border_clr = min_b;
      er.pass_side = pass_side;

      const double lat_a = v_c * v_c * std::abs(er.cmd_kappa);
      er.feasible = (min_c >= cfg_.min_cone_clearance_m) &&
                    (min_b >= eff_min_border) &&
                    (lat_a <= cfg_.max_lat_accel_mps2 * 1.25 || v_c <= cfg_.min_pass_speed_mps + 0.04);

      const double avg_dev = dev_sum / static_cast<double>(n_steps);
      const double cone_soft = std::max(0.0, cfg_.preferred_cone_clearance_m - min_c);
      const double border_soft = std::max(0.0, cfg_.preferred_border_clearance_m - min_b);
      const double side_flip_cost = (committed_side_ != 0 && pass_side != committed_side_) ? 0.50 : 0.0;
      const double map_bias_cost =
        (committed_side_ == 0 && in.map_bias_dir != 0 && pass_side != in.map_bias_dir) ? 0.06 : 0.0;
      er.cost =
        2.4 * avg_dev +
        0.18 * std::abs(er.cmd_kappa - kappa_nom) +
        0.14 * std::abs(er.cmd_kappa - last_kappa_) +
        8.0 * cone_soft +
        6.0 * border_soft +
        0.40 * std::max(0.0, v_nom_pos - v_c) +
        side_flip_cost +
        map_bias_cost +
        (is_nominal_zero ? -0.02 : 0.0);
      return er;
    };

    // Nominal safety check first (only at speed <= v_hi)
    const EvalResult nom_eval = (v_nom_pos > 0.0)
      ? eval_candidate(v_hi, 0.0, 0.28, true)
      : EvalResult{};
    const bool off_corridor_safe = in.corridor.valid &&
      ((std::abs(d_cone) - primary_r_) > hw_cone + 0.06) &&
      (nom_eval.min_cone_clr >= 0.08);
    const bool comfortable_nom_safe =
      nom_eval.feasible &&
      nom_eval.min_cone_clr >= cfg_.preferred_cone_clearance_m &&
      nom_eval.min_border_clr >= cfg_.preferred_border_clearance_m &&
      s_cone_rel > cfg_.front_overhang_m + 0.22;
    const bool zero_intrusion_cone =
      (nom_eval.min_cone_clr >= 0.12 && s_cone_rel > cfg_.front_overhang_m + 0.10) ||
      off_corridor_safe;
    if (v_nom_pos > 0.0 && committed_side_ == 0 && (comfortable_nom_safe || zero_intrusion_cone)) {
      // Nominal trajectory is already comfortably safe or cone is off-corridor -> minimal disturbance!
      blocked_votes_ = 0;
      phase_ = ConeTrajPhase::PREVIEW;
      out.phase = ConeTrajPhase::PREVIEW;
      out.override_control = (v_hi < v_nom_pos - 0.02);
      out.side = nom_eval.pass_side;
      out.speed = v_hi;
      out.yaw = clamp_yaw(v_hi * kappa_nom);
      out.recommended_speed_cap_mps = v_pre_brake;
      out.selected_kappa_inv_m = kappa_nom;
      out.cone_x_m = cone_x;
      out.cone_y_m = cone_y;
      out.cone_r_m = primary_r_;
      out.min_cone_clear_m = nom_eval.min_cone_clr;
      out.min_border_clear_m = nom_eval.min_border_clr;
      out.left_gap_m = left_gap;
      out.right_gap_m = right_gap;
      out.corridor_conf = conf_cone;
      out.reason = "nominal_clearly_safe";
      last_cmd_yaw_ = out.override_control ? out.yaw : in.nominal_yaw_rps;
      last_cmd_speed_ = out.override_control ? out.speed : in.nominal_speed_mps;
      last_kappa_ = kappa_nom;
      push_cmd_kappa(last_cmd_yaw_ / std::max(0.14, last_cmd_speed_));
      return out;
    }

    // Search S-curve MPC lattice across {v_hi, v_mid, v_lo} x d_off x L_la; early-stop on first feasible speed
    static constexpr std::array<double, 2> kLookaheads{0.16, 0.26};
    EvalResult best_feas;
    EvalResult best_least;
    double best_least_score = -1e9;

    auto search_speed_idx = [&](size_t s_idx) {
      const double v_c = cand_speeds[s_idx];
      if (v_c <= 0.01) return;
      for (size_t yi = 0; yi < n_yoff; ++yi) {
        const double d_off = cand_yoff[yi];
        for (double L_la : kLookaheads) {
          const EvalResult er = eval_candidate(v_c, d_off, L_la, false);
          if (er.feasible && er.cost < best_feas.cost) {
            best_feas = er;
          }
          const double cone_viol = std::max(0.0, cfg_.min_cone_clearance_m - er.min_cone_clr);
          const double border_viol = std::max(0.0, eff_min_border - er.min_border_clr);
          const bool side_flipped = (committed_side_ != 0 && er.pass_side != committed_side_);
          const double score =
            -12.0 * cone_viol - 2.0 * border_viol +
            0.35 * std::min(er.min_cone_clr, er.min_border_clr) -
            (side_flipped ? 0.60 : 0.0) -
            0.04 * std::abs(er.cmd_kappa - last_kappa_) -
            0.02 * std::abs(er.cmd_kappa - kappa_nom);
          if (score > best_least_score) {
            best_least_score = score;
            best_least = er;
          }
        }
      }
    };

    if (v_nom_pos > 0.0) {
      for (size_t si = 0; si < 3U; ++si) {
        search_speed_idx(si);
        if (best_feas.feasible) {
          break;
        }
      }
      if (!best_feas.feasible) {
        search_speed_idx(3U);  // crawl_speed fallback
      }
    }

    // Check physically blocked corridor guard using true Frenet perpendicular gaps + multi-frame confirm
    const double car_w = 2.0 * cfg_.vehicle_half_width_m;
    const bool corridor_physically_blocked =
      in.corridor.valid && conf_cone >= 0.65 && s_cone_rel <= 0.62 &&
      left_gap < (car_w - 0.020) && right_gap < (car_w - 0.020) &&
      !best_feas.feasible;

    if (corridor_physically_blocked) {
      blocked_votes_++;
    } else {
      blocked_votes_ = 0;
    }

    if (corridor_physically_blocked && blocked_votes_ >= std::max(1, cfg_.blocked_confirm_frames)) {
      phase_ = ConeTrajPhase::INFEASIBLE_STOP;
      out.phase = ConeTrajPhase::INFEASIBLE_STOP;
      out.override_control = true;
      out.infeasible_blocked = true;
      out.speed = 0.0;
      out.yaw = 0.0;
      out.recommended_speed_cap_mps = 0.0;
      out.cone_x_m = cone_x;
      out.cone_y_m = cone_y;
      out.cone_r_m = primary_r_;
      out.min_cone_clear_m = best_least.min_cone_clr;
      out.min_border_clear_m = best_least.min_border_clr;
      out.left_gap_m = left_gap;
      out.right_gap_m = right_gap;
      out.corridor_conf = conf_cone;
      out.reason = "corridor_blocked_stop";
      last_cmd_speed_ = 0.0;
      last_cmd_yaw_ = 0.0;
      last_kappa_ = 0.0;
      push_cmd_kappa(0.0);
      return out;
    }

    EvalResult chosen = best_feas.feasible ? best_feas : best_least;
    if (!best_feas.feasible && corridor_physically_blocked) {
      chosen.speed = std::min(chosen.speed, cfg_.crawl_speed_mps);
    }
    if (s_cone_rel <= 0.60 && conf_cone >= 0.55 &&
        (best_feas.feasible || cone_x <= 0.48))
    {
      if (committed_side_ == 0 || best_feas.feasible) {
        committed_side_ = chosen.pass_side;
      }
    }

    phase_ = (phase_ == ConeTrajPhase::AVOIDING ||
              (chosen.pass_side != 0 && (cone_x <= 0.62 || !nom_eval.feasible)))
      ? ConeTrajPhase::AVOIDING
      : ConeTrajPhase::PREVIEW;

    const double target_yaw = clamp_yaw(chosen.speed * chosen.cmd_kappa);
    const double max_dyaw = cfg_.max_yaw_slew_rps2 * dt;
    const double yaw_cmd = (last_step_sec_ >= 0.0 && primary_hits_ > 1)
      ? clamp_yaw(std::clamp(target_yaw, last_cmd_yaw_ - max_dyaw, last_cmd_yaw_ + max_dyaw))
      : target_yaw;

    last_cmd_speed_ = chosen.speed;
    last_cmd_yaw_ = yaw_cmd;
    last_kappa_ = chosen.cmd_kappa;
    push_cmd_kappa(yaw_cmd / std::max(0.14, chosen.speed));

    out.phase = phase_;
    out.override_control = true;
    out.used_least_violation = !best_feas.feasible;
    out.side = chosen.pass_side;
    out.speed = chosen.speed;
    out.yaw = yaw_cmd;
    out.recommended_speed_cap_mps = v_pre_brake;
    out.selected_kappa_inv_m = chosen.cmd_kappa;
    out.cone_x_m = cone_x;
    out.cone_y_m = cone_y;
    out.cone_r_m = primary_r_;
    out.min_cone_clear_m = chosen.min_cone_clr;
    out.min_border_clear_m = chosen.min_border_clr;
    out.left_gap_m = left_gap;
    out.right_gap_m = right_gap;
    out.corridor_conf = conf_cone;
    out.reason = best_feas.feasible ? "traj_feasible" : "traj_least_violation";
    return out;
  }

private:
  double obb_circle_clearance(
    double rx, double ry, double th, double cx, double cy, double cr) const
  {
    const double ct = std::cos(th), st = std::sin(th);
    const double dx = cx - rx, dy = cy - ry;
    const double lx = ct * dx + st * dy;
    const double ly = -st * dx + ct * dy;
    const double qx = std::clamp(lx, -cfg_.rear_overhang_m, cfg_.front_overhang_m);
    const double qy = std::clamp(ly, -cfg_.vehicle_half_width_m, cfg_.vehicle_half_width_m);
    return std::hypot(lx - qx, ly - qy) - cr;
  }

  bool has_visible_cone_ahead(const ConeTrajInput & in) const
  {
    const size_t n = std::min(in.num_cones, in.cones.size());
    for (size_t i = 0; i < n; ++i) {
      if (!in.cones[i].seen) continue;
      double xc = 0.0, yc = 0.0;
      if (homography_.pixel_to_ground(in.cones[i].cone_u, in.cones[i].cone_v, &xc, &yc)) {
        if (xc >= homography_.range_near_m - 0.02 && xc <= cfg_.preview_max_x_m) {
          if (in.odom_valid) {
            double wx = 0.0, wy = 0.0;
            local_to_world(
              in.odom_x_m, in.odom_y_m, in.odom_yaw_rad,
              xc + cfg_.front_overhang_m, yc, &wx, &wy);
            if (consumed_valid_ &&
                std::hypot(wx - consumed_wx_, wy - consumed_wy_) <= cfg_.consumed_suppress_radius_m)
            {
              continue;
            }
          }
          return true;
        }
      }
    }
    return false;
  }

  double clamp_yaw(double y) const
  {
    return std::clamp(y, -cfg_.max_yaw_rate_rps, cfg_.max_yaw_rate_rps);
  }

  static void local_to_world(
    double ox, double oy, double oyaw, double bx, double by, double * wx, double * wy)
  {
    const double c = std::cos(oyaw), s = std::sin(oyaw);
    *wx = ox + c * bx - s * by;
    *wy = oy + s * bx + c * by;
  }

  static void world_to_local(
    double ox, double oy, double oyaw, double wx, double wy, double * bx, double * by)
  {
    const double c = std::cos(oyaw), s = std::sin(oyaw);
    const double dx = wx - ox, dy = wy - oy;
    *bx = c * dx + s * dy;
    *by = -s * dx + c * dy;
  }

  void push_cmd_kappa(double k)
  {
    recent_cmd_kappa_[0] = recent_cmd_kappa_[1];
    recent_cmd_kappa_[1] = std::clamp(k, -cfg_.max_kappa_inv_m, cfg_.max_kappa_inv_m);
  }

  ConeTrajConfig cfg_{};
  GroundHomography homography_{};
  ConeTrajPhase phase_{ConeTrajPhase::IDLE};

  bool primary_valid_{false};
  double primary_wx_{0.0};
  double primary_wy_{0.0};
  double primary_r_{0.055};
  double primary_last_seen_sec_{-1.0};
  int primary_hits_{0};
  int committed_side_{0};
  int clear_votes_{0};
  int blocked_votes_{0};

  bool consumed_valid_{false};
  double consumed_wx_{0.0};
  double consumed_wy_{0.0};

  bool prev_odom_valid_{false};
  double prev_odom_x_{0.0};
  double prev_odom_y_{0.0};

  double last_step_sec_{-1.0};
  double last_cmd_yaw_{0.0};
  double last_cmd_speed_{0.0};
  double last_kappa_{0.0};
  double last_speed_cap_{0.0};
  std::array<double, 2> recent_cmd_kappa_{{0.0, 0.0}};

  double rejoin_start_sec_{-1.0};
  double rejoin_start_yaw_{0.0};
  double rejoin_start_speed_{0.0};
};

}  // namespace line_follower

#endif  // LINE_FOLLOWER_GROUND_CONE_TRAJECTORY_PLANNER_HPP_
