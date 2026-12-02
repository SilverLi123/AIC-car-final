#ifndef LINE_FOLLOWER_GROUND_CONE_AVOIDANCE_HPP_
#define LINE_FOLLOWER_GROUND_CONE_AVOIDANCE_HPP_

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace line_follower {

enum class GroundConePhase : int {
  IDLE = 0,
  PREVIEW = 1,
  LOCKED = 2,
  REAR_CLEAR_HOLD = 3,
  RECOVERING = 4,
};

inline const char * ground_phase_name(GroundConePhase phase)
{
  switch (phase) {
    case GroundConePhase::PREVIEW:         return "PREVIEW";
    case GroundConePhase::LOCKED:          return "LOCKED";
    case GroundConePhase::REAR_CLEAR_HOLD: return "REAR_CLEAR_HOLD";
    case GroundConePhase::RECOVERING:      return "RECOVERING";
    case GroundConePhase::IDLE:
    default:                               return "IDLE";
  }
}

struct GroundHomography {
  // Row-major 3x3 homography mapping pixel (u, v, 1)^T -> ground (X_right * w, Y_fwd * w, w)^T
  std::array<double, 9> h{
    1.0, 0.0, -340.5,
    0.0, -0.45784440290729594, 429.4079449372339,
    0.0, 8.890323406527243, -1607.002988683968
  };
  int width{640};
  int height{480};
  double front_offset_m{0.155};
  double range_near_m{0.10};
  double range_far_m{0.65};
  double error_m{0.02};
  bool valid{false};

  static GroundHomography checked_default_20261030()
  {
    GroundHomography g;
    g.valid = true;
    return g;
  }

  void set_matrix(
    const std::array<double, 9> & mat,
    int img_w = 640,
    int img_h = 480,
    double front_off_m = 0.155,
    double r_near = 0.10,
    double r_far = 0.65,
    double err_m = 0.02)
  {
    h = mat;
    width = img_w;
    height = img_h;
    front_offset_m = front_off_m;
    range_near_m = r_near;
    range_far_m = r_far;
    error_m = err_m;
    valid = (width > 0 && height > 0 && range_far_m > range_near_m && error_m >= 0.0);
  }

  // Resolve file path across workspace, ROS share dirs (AMENT_PREFIX_PATH), or car paths.
  bool load_from_json_with_search(const std::string & path_hint)
  {
    if (path_hint.empty()) {
      return false;
    }
    if (path_hint == "builtin" || path_hint == "default_20261030") {
      *this = checked_default_20261030();
      return true;
    }

    std::vector<std::string> candidates;
    candidates.push_back(path_hint);
    if (path_hint[0] != '/') {
      candidates.push_back("src/line_follow_ws/src/line_follower/" + path_hint);
      candidates.push_back("/home/sunrise/aic_car_v2_20261126/src/line_follow_ws/src/line_follower/" + path_hint);
      if (const char * env = std::getenv("AMENT_PREFIX_PATH")) {
        std::stringstream ss(env);
        std::string item;
        while (std::getline(ss, item, ':')) {
          if (!item.empty()) {
            candidates.push_back(item + "/share/line_follower/" + path_hint);
          }
        }
      }
    }

    for (const auto & cand : candidates) {
      if (load_from_json(cand)) {
        return true;
      }
    }
    return false;
  }

  bool load_from_json(const std::string & filepath)
  {
    std::ifstream ifs(filepath);
    if (!ifs.is_open()) {
      return false;
    }
    std::ostringstream buf;
    buf << ifs.rdbuf();
    const std::string text = buf.str();

    const std::size_t gp_pos = text.find("\"ground_projection\"");
    if (gp_pos == std::string::npos) {
      return false;
    }
    const std::string sub = text.substr(gp_pos);

    auto extract_number = [&](const char * key, double * out) -> bool {
      const std::size_t k = sub.find(std::string("\"") + key + "\"");
      if (k == std::string::npos) {
        return false;
      }
      const std::size_t colon = sub.find(':', k);
      if (colon == std::string::npos) {
        return false;
      }
      std::size_t p = colon + 1;
      while (p < sub.size() && (std::isspace(static_cast<unsigned char>(sub[p])))) {
        ++p;
      }
      char * endp = nullptr;
      const double v = std::strtod(sub.c_str() + p, &endp);
      if (endp == sub.c_str() + p || !std::isfinite(v)) {
        return false;
      }
      *out = v;
      return true;
    };

    auto extract_numbers_in_array = [&](const char * key, std::size_t count, double * out) -> bool {
      const std::size_t k = sub.find(std::string("\"") + key + "\"");
      if (k == std::string::npos) {
        return false;
      }
      std::size_t p = sub.find('[', k);
      if (p == std::string::npos) {
        return false;
      }
      int depth = 0;
      std::size_t idx = 0;
      while (p < sub.size()) {
        const char ch = sub[p];
        if (ch == '[') {
          ++depth;
          ++p;
        } else if (ch == ']') {
          --depth;
          ++p;
          if (depth <= 0) {
            break;
          }
        } else if (
          ch == '-' || ch == '+' || ch == '.' ||
          std::isdigit(static_cast<unsigned char>(ch)))
        {
          char * endp = nullptr;
          const double val = std::strtod(sub.c_str() + p, &endp);
          if (endp != sub.c_str() + p && std::isfinite(val)) {
            if (idx < count) {
              out[idx++] = val;
            }
            p = static_cast<std::size_t>(endp - sub.c_str());
          } else {
            ++p;
          }
        } else {
          ++p;
        }
      }
      return idx == count;
    };

    // Check validated: true
    const std::size_t val_pos = sub.find("\"validated\"");
    if (val_pos == std::string::npos) {
      return false;
    }
    const std::size_t colon_v = sub.find(':', val_pos);
    if (colon_v == std::string::npos) {
      return false;
    }
    const std::string val_tail = sub.substr(colon_v + 1, 16);
    if (val_tail.find("true") == std::string::npos && val_tail.find('1') == std::string::npos) {
      return false;
    }

    double w_d = 0.0, h_d = 0.0, fo = 0.0, err = 0.0;
    std::array<double, 2> rng{};
    std::array<double, 9> mat{};
    if (!extract_number("width", &w_d) ||
        !extract_number("height", &h_d) ||
        !extract_number("front_offset_m", &fo) ||
        !extract_number("error_m", &err) ||
        !extract_numbers_in_array("range_m", 2U, rng.data()) ||
        !extract_numbers_in_array("homography", 9U, mat.data()))
    {
      return false;
    }

    set_matrix(
      mat,
      static_cast<int>(std::llround(w_d)),
      static_cast<int>(std::llround(h_d)),
      fo,
      rng[0],
      rng[1],
      err);
    return valid;
  }

  bool pixel_to_ground(double u, double v, double * out_x_fwd_cam_m, double * out_y_left_m) const
  {
    if (!valid || out_x_fwd_cam_m == nullptr || out_y_left_m == nullptr) {
      return false;
    }
    const double den = h[6] * u + h[7] * v + h[8];
    if (!(den > 1e-6)) {
      return false;
    }
    const double gx_right = (h[0] * u + h[1] * v + h[2]) / den;
    const double gy_fwd = (h[3] * u + h[4] * v + h[5]) / den;
    if (!std::isfinite(gx_right) || !std::isfinite(gy_fwd) || gy_fwd < 0.05 || gy_fwd > 1.50) {
      return false;
    }
    *out_x_fwd_cam_m = gy_fwd;
    *out_y_left_m = -gx_right;
    return true;
  }

  double uncertainty_at(double x_fwd_cam_m) const
  {
    return error_m + 0.03 * std::max(0.0, x_fwd_cam_m - range_far_m);
  }
};

struct GroundConeConfig {
  double vehicle_half_width_m{0.095};
  double front_overhang_m{0.155};
  double rear_overhang_m{0.120};
  double safety_margin_m{0.020};
  double rear_clear_margin_m{0.020};
  double max_lat_accel_mps2{0.38};
  double recovery_sec{0.25};

  double preview_max_x_m{0.66};
  double lock_dist_m{0.40};
  double lock_emerg_dist_m{0.44};
  int lock_confirm_hits{2};
  bool preview_override_control{true};
  double nominal_road_width_m{0.47};
  double min_pass_speed_mps{0.22};
  double max_pass_speed_mps{0.54};
  double tight_gap_speed_mps{0.26};
  double max_kappa_inv_m{3.8};
  double max_yaw_rate_rps{1.55};
  double max_yaw_slew_rps2{5.5};
  double max_avoid_delta_yaw_rps{0.82};
  double preview_delta_scale{0.45};
  double stale_timeout_sec{1.80};
  double consumed_suppress_radius_m{0.20};
};

struct GroundConeInput {
  double now_sec{0.0};
  bool cone_seen{false};
  double cone_u{0.0};
  double cone_v{0.0};
  double cone_left_u{0.0};
  double cone_right_u{0.0};

  bool road_edges_valid{false};
  double road_left_u{0.0};
  double road_right_u{0.0};
  bool road_left_bounded{false};
  bool road_right_bounded{false};

  bool odom_valid{false};
  double odom_x_m{0.0};
  double odom_y_m{0.0};
  double odom_yaw_rad{0.0};
  double odom_speed_mps{0.0};

  double nominal_speed_mps{0.0};
  double nominal_yaw_rps{0.0};
  double line_target_u{320.0};
  bool line_target_valid{false};
};

struct GroundConeDecision {
  GroundConePhase phase{GroundConePhase::IDLE};
  bool override_control{false};
  int side{0};  // +1 = pass LEFT of cone (y > y_cone), -1 = pass RIGHT of cone (y < y_cone)
  double speed{0.0};
  double yaw{0.0};

  double cone_x_m{0.0};
  double cone_y_m{0.0};
  double cone_r_m{0.0};
  double left_gap_m{0.0};
  double right_gap_m{0.0};
  double req_width_m{0.0};
  double chosen_margin_m{0.0};
  double target_y_m{0.0};
  double rear_rel_x_m{0.0};
  const char * reason{"idle"};
};

class GroundConeAvoidance {
public:
  GroundConeAvoidance() = default;

  void set_config(const GroundConeConfig & cfg) { config_ = cfg; }
  const GroundConeConfig & config() const { return config_; }

  void set_homography(const GroundHomography & h) { homography_ = h; }
  const GroundHomography & homography() const { return homography_; }

  void reset()
  {
    phase_ = GroundConePhase::IDLE;
    side_ = 0;
    preview_side_ = 0;
    hits_ = 0;
    clear_votes_ = 0;
    side_flip_votes_ = 0;
    cone_world_valid_ = false;
    consumed_valid_ = false;
    last_seen_sec_ = -1.0;
    recovery_start_sec_ = -1.0;
    last_update_sec_ = -1.0;
    last_lane_valid_ = false;
    observed_road_width_m_ = config_.nominal_road_width_m;
    last_cmd_yaw_ = 0.0;
    last_avoid_yaw_ = 0.0;
    rear_hold_speed_cap_mps_ = config_.max_pass_speed_mps;
    prev_raw_odom_valid_ = false;
    rel_x_m_ = 0.0;
    rel_y_m_ = 0.0;
    rel_yaw_rad_ = 0.0;
  }

  GroundConeDecision step(const GroundConeInput & in)
  {
    GroundConeDecision out;
    out.speed = in.nominal_speed_mps;
    out.yaw = in.nominal_yaw_rps;

    if (!homography_.valid) {
      out.reason = "homography_invalid";
      return out;
    }

    const double dt = (last_update_sec_ > 0.0) ?
      std::clamp(in.now_sec - last_update_sec_, 0.015, 0.12) : 0.04;
    last_update_sec_ = in.now_sec;

    // Maintain a jump-free & float32-overflow-proof local pose even if base /odom jumps on NTP sync.
    if (in.odom_valid) {
      const bool finite_odom =
        std::isfinite(in.odom_x_m) && std::isfinite(in.odom_y_m) && std::isfinite(in.odom_yaw_rad);
      const bool mag_ok =
        finite_odom && (std::abs(in.odom_x_m) < 1e4) && (std::abs(in.odom_y_m) < 1e4);
      if (!prev_raw_odom_valid_) {
        prev_raw_odom_valid_ = finite_odom;
        prev_raw_odom_x_ = in.odom_x_m;
        prev_raw_odom_y_ = in.odom_y_m;
        prev_raw_odom_yaw_ = finite_odom ? in.odom_yaw_rad : 0.0;
        rel_x_m_ = mag_ok ? in.odom_x_m : 0.0;
        rel_y_m_ = mag_ok ? in.odom_y_m : 0.0;
        rel_yaw_rad_ = finite_odom ? in.odom_yaw_rad : 0.0;
      } else if (finite_odom) {
        const double raw_dx = in.odom_x_m - prev_raw_odom_x_;
        const double raw_dy = in.odom_y_m - prev_raw_odom_y_;
        const double raw_dyaw = in.odom_yaw_rad - prev_raw_odom_yaw_;
        const double step_d = std::hypot(raw_dx, raw_dy);
        const bool quantized_freeze =
          (step_d < 1e-5) && (std::abs(in.odom_speed_mps) * dt > 0.002);
        const bool healthy_pos = mag_ok && (step_d <= 2.5) && !quantized_freeze;
        const bool healthy_yaw = std::abs(raw_dyaw) <= 1.2;

        if (healthy_yaw) {
          rel_yaw_rad_ += raw_dyaw;
        } else {
          rel_yaw_rad_ += last_cmd_yaw_ * dt;
        }
        if (healthy_pos) {
          rel_x_m_ += raw_dx;
          rel_y_m_ += raw_dy;
        } else {
          rel_x_m_ += in.odom_speed_mps * dt * std::cos(rel_yaw_rad_);
          rel_y_m_ += in.odom_speed_mps * dt * std::sin(rel_yaw_rad_);
        }
        prev_raw_odom_x_ = in.odom_x_m;
        prev_raw_odom_y_ = in.odom_y_m;
        prev_raw_odom_yaw_ = in.odom_yaw_rad;
      }
    } else {
      prev_raw_odom_valid_ = false;
    }

    const double cos_y = std::cos(rel_yaw_rad_);
    const double sin_y = std::sin(rel_yaw_rad_);
    auto local_to_world = [&](double lx, double ly, double * wx, double * wy) {
      *wx = rel_x_m_ + lx * cos_y - ly * sin_y;
      *wy = rel_y_m_ + lx * sin_y + ly * cos_y;
    };
    auto world_to_local = [&](double wx, double wy, double * lx, double * ly) {
      const double dx = wx - rel_x_m_;
      const double dy = wy - rel_y_m_;
      *lx = dx * cos_y + dy * sin_y;
      *ly = -dx * sin_y + dy * cos_y;
    };

    // Recovering blend takes effect once active cone has cleared the rear bumper.
    if (phase_ == GroundConePhase::RECOVERING) {
      // Allow immediate re-entry if a genuinely new cone appears ahead.
      bool new_cone_ahead = false;
      if (in.cone_seen) {
        double nx = 0.0, ny = 0.0;
        if (homography_.pixel_to_ground(in.cone_u, in.cone_v, &nx, &ny)) {
          double wx = 0.0, wy = 0.0;
          local_to_world(nx + config_.front_overhang_m, ny, &wx, &wy);
          if (!consumed_valid_ ||
              std::hypot(wx - consumed_world_x_, wy - consumed_world_y_) > config_.consumed_suppress_radius_m)
          {
            new_cone_ahead = true;
          }
        }
      }
      if (!new_cone_ahead) {
        const double alpha_raw =
          std::clamp((in.now_sec - recovery_start_sec_) / std::max(0.10, config_.recovery_sec), 0.0, 1.0);
        if (alpha_raw >= 1.0) {
          clear_active_tracking(true);
          phase_ = GroundConePhase::IDLE;
          out.phase = phase_;
          out.reason = "recovery_complete";
          last_cmd_yaw_ = in.nominal_yaw_rps;
          return out;
        }
        const double w_blend = 0.5 * (1.0 - std::cos(3.14159265358979323846 * alpha_raw));
        const double raw_yaw = (1.0 - w_blend) * last_avoid_yaw_ + w_blend * in.nominal_yaw_rps;
        double rec_speed = in.nominal_speed_mps;
        double yaw_cmd = 0.0;
        apply_yaw_and_speed_limit(
          raw_yaw, in.nominal_speed_mps, dt, 1.25, in.odom_valid, in.odom_speed_mps,
          true, false, &rec_speed, &yaw_cmd);

        out.phase = GroundConePhase::RECOVERING;
        out.override_control = true;
        out.side = side_;
        out.speed = rec_speed;
        out.yaw = yaw_cmd;
        out.reason = "cosine_recovering";
        return out;
      }
      // Fall through to handle new cone cleanly.
      clear_active_tracking(false);
      phase_ = GroundConePhase::IDLE;
    }

    // 1) Project visible cone measurement to ground / world coordinates.
    bool valid_cone_meas = false;
    double meas_x_cam = 0.0;
    double meas_x_body = 0.0;
    double meas_y_body = 0.0;
    double meas_r_m = 0.055;

    if (in.cone_seen && homography_.pixel_to_ground(in.cone_u, in.cone_v, &meas_x_cam, &meas_y_body)) {
      if (meas_x_cam >= homography_.range_near_m - 0.03 &&
          meas_x_cam <= config_.preview_max_x_m)
      {
        meas_x_body = meas_x_cam + config_.front_overhang_m;

        double xl = 0.0, yl = 0.0, xr = 0.0, yr = 0.0;
        if (in.cone_right_u > in.cone_left_u &&
            homography_.pixel_to_ground(in.cone_left_u, in.cone_v, &xl, &yl) &&
            homography_.pixel_to_ground(in.cone_right_u, in.cone_v, &xr, &yr))
        {
          meas_r_m = std::clamp(0.5 * (yl - yr), 0.040, 0.068);
        }

        double wx = 0.0, wy = 0.0;
        if (in.odom_valid) {
          local_to_world(meas_x_body, meas_y_body, &wx, &wy);
        } else {
          wx = meas_x_body;
          wy = meas_y_body;
        }

        const bool is_consumed =
          in.odom_valid && consumed_valid_ &&
          std::hypot(wx - consumed_world_x_, wy - consumed_world_y_) <= config_.consumed_suppress_radius_m;
        if (!is_consumed) {
          const bool fov_bottom_clipped =
            (in.cone_v >= static_cast<double>(homography_.height) - 2.0);
          const bool fov_side_clipped =
            (in.cone_right_u > in.cone_left_u) &&
            ((in.cone_left_u <= 1.5) ||
             (in.cone_right_u >= static_cast<double>(homography_.width) - 2.5));
          double tracked_x_now = 0.0, tracked_y_now = 0.0;
          const bool has_tracked_odom = cone_world_valid_ && in.odom_valid;
          if (has_tracked_odom) {
            world_to_local(cone_world_x_, cone_world_y_, &tracked_x_now, &tracked_y_now);
          }
          // Once the cone is close to the front bumper and clipped at the bottom/side FOV edge,
          // pixel_to_ground() clamps x_cam at ~0.08m; do not EMA-drag cone_world_ forward with the car.
          const bool fov_close_clipped_same_cone =
            has_tracked_odom &&
            (std::hypot(wx - cone_world_x_, wy - cone_world_y_) <= 0.28 ||
             (std::abs(meas_y_body - tracked_y_now) <= 0.22 &&
              tracked_x_now <= config_.front_overhang_m + 0.12)) &&
            ((fov_bottom_clipped && tracked_x_now <= config_.front_overhang_m + 0.12) ||
             (fov_side_clipped && tracked_x_now <= config_.front_overhang_m + 0.08));

          if (fov_close_clipped_same_cone) {
            valid_cone_meas = (tracked_x_now > config_.front_overhang_m - 0.01);
            last_seen_sec_ = in.now_sec;
          } else {
            valid_cone_meas = true;
            cone_radius_m_ = meas_r_m;
            if (!cone_world_valid_ ||
                (!in.odom_valid) ||
                (side_ == 0 && std::hypot(wx - cone_world_x_, wy - cone_world_y_) > 0.25))
            {
              cone_world_x_ = wx;
              cone_world_y_ = wy;
              cone_world_valid_ = true;
              last_seen_sec_ = in.now_sec;
              hits_ = 1;
            } else if (std::hypot(wx - cone_world_x_, wy - cone_world_y_) <= 0.28) {
              cone_world_x_ = 0.70 * cone_world_x_ + 0.30 * wx;
              cone_world_y_ = 0.70 * cone_world_y_ + 0.30 * wy;
              last_seen_sec_ = in.now_sec;
              hits_ += 1;
            } else if (in.odom_valid) {
              // Do not refresh last_seen_sec_ when only a different cone > 0.28m away is visible:
              // let stale/missing primary cone drop cleanly and immediately acquire the closer one.
              const double tracked_unseen = (last_seen_sec_ >= 0.0) ? (in.now_sec - last_seen_sec_) : 0.0;
              if (tracked_x_now > config_.front_overhang_m + 0.16 &&
                  meas_x_body < tracked_x_now - 0.10 &&
                  tracked_unseen >= 0.15)
              {
                clear_active_tracking(false);
                side_ = 0;
                cone_world_x_ = wx;
                cone_world_y_ = wy;
                cone_world_valid_ = true;
                last_seen_sec_ = in.now_sec;
                hits_ = 1;
              }
            }
          }
        }
      }
    }

    if (!cone_world_valid_) {
      out.phase = GroundConePhase::IDLE;
      out.reason = "no_cone";
      last_cmd_yaw_ = in.nominal_yaw_rps;
      return out;
    }

    // Current relative pose of tracked cone in body rear-axle coordinates.
    double cone_x = meas_x_body;
    double cone_y = meas_y_body;
    if (in.odom_valid) {
      world_to_local(cone_world_x_, cone_world_y_, &cone_x, &cone_y);
    } else if (!valid_cone_meas) {
      // Without odom, drop cleanly if cone lost
      clear_active_tracking(false);
      phase_ = GroundConePhase::IDLE;
      out.reason = "cone_lost_no_odom";
      return out;
    }

    const double unseen_sec = (last_seen_sec_ >= 0.0) ? (in.now_sec - last_seen_sec_) : 0.0;

    // Release cleanly if a far-ahead cone vanishes laterally around a curve (avoid ghost-locking off-track).
    if (side_ != 0 && !valid_cone_meas && cone_x > config_.front_overhang_m + 0.14) {
      if (std::abs(cone_y) > 0.30) {
        clear_active_tracking(true);
        phase_ = GroundConePhase::IDLE;
        out.phase = GroundConePhase::IDLE;
        out.override_control = false;
        out.reason = "cone_cleared_laterally";
        last_cmd_yaw_ = in.nominal_yaw_rps;
        return out;
      } else if (unseen_sec > 0.30) {
        clear_active_tracking(true);
        phase_ = GroundConePhase::RECOVERING;
        recovery_start_sec_ = in.now_sec;
        last_avoid_yaw_ = last_cmd_yaw_;
        double rec_speed = in.nominal_speed_mps;
        double rec_yaw = last_avoid_yaw_;
        apply_yaw_and_speed_limit(
          last_avoid_yaw_, in.nominal_speed_mps, dt, 1.25, in.odom_valid, in.odom_speed_mps,
          true, false, &rec_speed, &rec_yaw);
        out.phase = GroundConePhase::RECOVERING;
        out.override_control = true;
        out.side = 0;
        out.speed = rec_speed;
        out.yaw = rec_yaw;
        out.reason = "cone_lost_ahead";
        return out;
      }
    }

    const double rear_clear_x_threshold =
      -(config_.rear_overhang_m + cone_radius_m_ + config_.rear_clear_margin_m);

    // 2) Check rear-bumper clearance when cone has passed the front FOV (!valid_cone_meas or x <= front).
    if (side_ != 0 && in.odom_valid) {
      const bool passed_front = (!valid_cone_meas && cone_x < config_.front_overhang_m + 0.12) ||
                                (cone_x < 0.0);
      const double lat_clearance_now = (side_ > 0) ? (0.0 - cone_y) : (cone_y - 0.0);
      if (passed_front &&
          (cone_x <= rear_clear_x_threshold ||
           (!valid_cone_meas && cone_x <= -0.05 &&
            lat_clearance_now >= config_.vehicle_half_width_m + cone_radius_m_ + 0.04)) &&
          in.odom_speed_mps >= -0.02)
      {
        clear_votes_ += 1;
      } else {
        clear_votes_ = 0;
      }

      if (clear_votes_ >= 2 || unseen_sec > config_.stale_timeout_sec) {
        consumed_world_x_ = cone_world_x_;
        consumed_world_y_ = cone_world_y_;
        consumed_valid_ = true;
        cone_world_valid_ = false;
        last_lane_valid_ = false;
        phase_ = GroundConePhase::RECOVERING;
        recovery_start_sec_ = in.now_sec;
        last_avoid_yaw_ = last_cmd_yaw_;
        clear_votes_ = 0;

        double rec_speed = in.nominal_speed_mps;
        double rec_yaw = last_avoid_yaw_;
        apply_yaw_and_speed_limit(
          last_avoid_yaw_, in.nominal_speed_mps, dt, 1.25, in.odom_valid, in.odom_speed_mps,
          true, false, &rec_speed, &rec_yaw);
        out.phase = GroundConePhase::RECOVERING;
        out.override_control = true;
        out.side = side_;
        out.speed = rec_speed;
        out.yaw = rec_yaw;
        out.rear_rel_x_m = cone_x;
        out.reason = "rear_cleared";
        return out;
      }
    } else if (!valid_cone_meas && side_ == 0 && unseen_sec > 0.25) {
      clear_active_tracking(false);
      phase_ = GroundConePhase::IDLE;
      out.reason = "preview_lost";
      return out;
    }

    // 3) Reconstruct metric road boundaries [y_road_right, y_road_left] at cone depth,
    // rejecting exterior white background walls (>0.65m wide or disjoint from nominal line target).
    double y_nom = 0.0;
    if (in.line_target_valid) {
      double xn = 0.0;
      if (!homography_.pixel_to_ground(in.line_target_u, in.cone_v, &xn, &y_nom)) {
        y_nom = 0.0;
      }
    }

    double y_road_left = 0.0;
    double y_road_right = 0.0;
    bool lane_ok = false;
    bool both_edges_ok = false;
    bool l_proj_seen = false;
    bool r_proj_seen = false;

    if (valid_cone_meas && in.road_edges_valid) {
      double xl = 0.0, yl = 0.0, xr = 0.0, yr = 0.0;
      const bool l_strict = in.road_left_bounded && (in.road_left_u > 14.0);
      const bool r_strict = in.road_right_bounded && (in.road_right_u < static_cast<double>(homography_.width) - 15.0);
      const bool l_proj = l_strict && homography_.pixel_to_ground(in.road_left_u, in.cone_v, &xl, &yl);
      const bool r_proj = r_strict && homography_.pixel_to_ground(in.road_right_u, in.cone_v, &xr, &yr);
      l_proj_seen = l_proj;
      r_proj_seen = r_proj;

      if (l_proj && r_proj && (yl - yr) >= 0.30 && (yl - yr) <= 0.65) {
        const double w_meas = std::clamp(yl - yr, 0.38, 0.56);
        observed_road_width_m_ = 0.85 * observed_road_width_m_ + 0.15 * w_meas;
        y_road_left = yl;
        y_road_right = yr;
        lane_ok = true;
        both_edges_ok = true;
      } else {
        // Choose candidate single edge that best brackets y_nom.
        const bool l_cand_ok = l_proj && (y_nom <= yl + 0.05) && (y_nom >= yl - observed_road_width_m_ - 0.05);
        const bool r_cand_ok = r_proj && (y_nom >= yr - 0.05) && (y_nom <= yr + observed_road_width_m_ + 0.05);
        if (l_cand_ok && (!r_cand_ok || std::abs((yl - 0.5 * observed_road_width_m_) - y_nom) <=
                                        std::abs((yr + 0.5 * observed_road_width_m_) - y_nom)))
        {
          y_road_left = yl;
          y_road_right = yl - observed_road_width_m_;
          lane_ok = true;
        } else if (r_cand_ok) {
          y_road_right = yr;
          y_road_left = yr + observed_road_width_m_;
          lane_ok = true;
        }
      }
    }

    if (lane_ok && in.odom_valid) {
      double wl_x = 0.0, wl_y = 0.0, wr_x = 0.0, wr_y = 0.0;
      local_to_world(cone_x, y_road_left, &wl_x, &wl_y);
      local_to_world(cone_x, y_road_right, &wr_x, &wr_y);
      lane_left_wx_ = wl_x;
      lane_left_wy_ = wl_y;
      lane_right_wx_ = wr_x;
      lane_right_wy_ = wr_y;
      last_lane_valid_ = true;
    } else if (!lane_ok) {
      if (last_lane_valid_ && in.odom_valid) {
        double lx = 0.0, rx = 0.0, yl_cached = 0.0, yr_cached = 0.0;
        world_to_local(lane_left_wx_, lane_left_wy_, &lx, &yl_cached);
        world_to_local(lane_right_wx_, lane_right_wy_, &rx, &yr_cached);
        const double cached_w = yl_cached - yr_cached;
        if (std::abs(lx - cone_x) <= 0.45 && std::abs(rx - cone_x) <= 0.45 &&
            cached_w >= 0.30 && cached_w <= 0.65)
        {
          y_road_left = yl_cached;
          y_road_right = yr_cached;
          lane_ok = true;
        } else {
          last_lane_valid_ = false;
        }
      }
      if (!lane_ok) {
        y_road_left = y_nom + 0.5 * observed_road_width_m_;
        y_road_right = y_nom - 0.5 * observed_road_width_m_;
        lane_ok = true;
      }
    }

    const bool curve_inner_clipped =
      valid_cone_meas && (!both_edges_ok) &&
      (((in.nominal_yaw_rps > 0.30 || (in.nominal_yaw_rps > 0.15 && cone_y > 0.22)) && !l_proj_seen) ||
       ((in.nominal_yaw_rps < -0.30 || (in.nominal_yaw_rps < -0.15 && cone_y < -0.22)) && !r_proj_seen));

    // 4) Rear-clear hold phase (cone already passed out of camera FOV, tail still passing cone).
    //    Once cone_x slips behind the front bumper (<= front_overhang - 0.01m), never re-lock
    //    into tight_gap LOCKED on a single bottom-edge pixel glimpse of the same cone.
    if (side_ != 0 && cone_x < config_.front_overhang_m + 0.14 &&
        (!valid_cone_meas || cone_x <= config_.front_overhang_m - 0.01))
    {
      if ((side_ > 0 && cone_y > 0.05) || (side_ < 0 && cone_y < -0.05)) {
        side_ = (cone_y >= 0.0) ? -1 : 1;
      }
      const double safe_lat = config_.vehicle_half_width_m + cone_radius_m_ + 0.015;
      const double lat_clearance = (side_ > 0) ? (0.0 - cone_y) : (cone_y - 0.0);
      if (in.odom_valid && cone_x <= 0.02 && lat_clearance >= safe_lat + 0.018 &&
          in.odom_speed_mps >= -0.02)
      {
        consumed_world_x_ = cone_world_x_;
        consumed_world_y_ = cone_world_y_;
        consumed_valid_ = true;
        cone_world_valid_ = false;
        last_lane_valid_ = false;
        phase_ = GroundConePhase::RECOVERING;
        recovery_start_sec_ = in.now_sec;
        last_avoid_yaw_ = last_cmd_yaw_;
        clear_votes_ = 0;

        double rec_speed = in.nominal_speed_mps;
        double rec_yaw = last_avoid_yaw_;
        apply_yaw_and_speed_limit(
          in.nominal_yaw_rps, in.nominal_speed_mps, dt, 1.35, in.odom_valid, in.odom_speed_mps,
          true, false, &rec_speed, &rec_yaw);
        out.phase = GroundConePhase::RECOVERING;
        out.override_control = true;
        out.side = side_;
        out.speed = rec_speed;
        out.yaw = rec_yaw;
        out.rear_rel_x_m = cone_x;
        out.reason = "rear_lat_cleared";
        return out;
      }

      if (phase_ != GroundConePhase::REAR_CLEAR_HOLD) {
        rear_hold_speed_cap_mps_ = in.odom_valid ?
          std::clamp(
            in.odom_speed_mps + 0.05,
            config_.min_pass_speed_mps,
            config_.max_pass_speed_mps) :
          config_.max_pass_speed_mps;
      }
      phase_ = GroundConePhase::REAR_CLEAR_HOLD;
      const double lat_margin_t = std::clamp((lat_clearance - safe_lat) / 0.05, 0.0, 1.0);
      const double x_prog = std::clamp((0.12 - cone_x) / 0.28, 0.0, 1.0);
      double return_allow = 0.35 + 0.35 * x_prog + 0.45 * lat_margin_t;

      const double lane_err =
        (in.line_target_valid && homography_.width > 0) ?
        (in.line_target_u / static_cast<double>(homography_.width) - 0.50) :
        0.0;
      const double edge_push = (side_ < 0) ? std::max(0.0, -lane_err) : std::max(0.0, lane_err);
      const double edge_emerg = std::clamp((edge_push - 0.16) / 0.12, 0.0, 1.0);
      return_allow += edge_emerg * std::max(0.0, config_.max_yaw_rate_rps - return_allow);

      double raw_yaw = in.nominal_yaw_rps;
      if (side_ > 0) {
        raw_yaw = std::max(raw_yaw, -return_allow);
        if (!in.line_target_valid) {
          raw_yaw = std::min(raw_yaw, 0.35);
        }
      } else {
        raw_yaw = std::min(raw_yaw, return_allow);
        if (!in.line_target_valid) {
          raw_yaw = std::max(raw_yaw, -0.35);
        }
      }
      const double hold_pre_speed = std::min(in.nominal_speed_mps, rear_hold_speed_cap_mps_);
      double speed_cmd = hold_pre_speed;
      double yaw_cmd = 0.0;
      apply_yaw_and_speed_limit(
        raw_yaw, hold_pre_speed, dt, 1.25, in.odom_valid, in.odom_speed_mps,
        true, (edge_emerg >= 0.01), &speed_cmd, &yaw_cmd);

      out.phase = phase_;
      out.override_control = true;
      out.side = side_;
      out.speed = speed_cmd;
      out.yaw = yaw_cmd;
      out.cone_x_m = cone_x;
      out.cone_y_m = cone_y;
      out.cone_r_m = cone_radius_m_;
      out.rear_rel_x_m = cone_x;
      out.reason = "rear_clear_hold";
      return out;
    }

    // 5) Compute curvature-swept footprint width and passable gaps.
    const double kappa_road = std::clamp(
      std::abs(in.nominal_yaw_rps) / std::max(0.15, std::abs(in.nominal_speed_mps)), 0.0, 3.5);
    const double swept_extra = std::min(
      0.030,
      0.38 * config_.front_overhang_m * config_.front_overhang_m * kappa_road +
      0.25 * config_.rear_overhang_m * config_.rear_overhang_m * kappa_road);
    const double x_cam_est = std::max(homography_.range_near_m, cone_x - config_.front_overhang_m);
    const double req_half_w =
      config_.vehicle_half_width_m + swept_extra + config_.safety_margin_m +
      std::min(0.015, homography_.uncertainty_at(x_cam_est));

    const double left_gap = y_road_left - (cone_y + cone_radius_m_);
    const double right_gap = (cone_y - cone_radius_m_) - y_road_right;
    const double left_margin = left_gap - 2.0 * config_.vehicle_half_width_m;
    const double right_margin = right_gap - 2.0 * config_.vehicle_half_width_m;

    const bool far_outside_lane =
      (cone_y + cone_radius_m_ < y_road_right - 0.04) ||
      (cone_y - cone_radius_m_ > y_road_left + 0.04) ||
      (std::abs(cone_y - 0.5 * (y_road_left + y_road_right)) > 0.36);
    if (far_outside_lane &&
        (side_ == 0 || (hits_ <= 3 && cone_x > config_.front_overhang_m + 0.25)))
    {
      clear_active_tracking(false);
      phase_ = GroundConePhase::IDLE;
      out.phase = GroundConePhase::IDLE;
      out.override_control = false;
      out.cone_x_m = cone_x;
      out.cone_y_m = cone_y;
      out.left_gap_m = left_gap;
      out.right_gap_m = right_gap;
      out.reason = "cone_outside_corridor";
      return out;
    }

    // 6) Select / lock bypass side (+1 pass LEFT, -1 pass RIGHT).
    int chosen_side = side_;
    bool rescued_side = false;
    if (chosen_side == 0) {
      const bool prev_clipped_inward_safe = is_clipped_curve_inward_safe(
        curve_inner_clipped, l_proj_seen, r_proj_seen, left_gap, right_gap,
        in.nominal_yaw_rps, 0.50);
      if (preview_side_ == 0) {
        if (prev_clipped_inward_safe) {
          preview_side_ = (in.nominal_yaw_rps >= 0.0) ? 1 : -1;
        } else if (std::abs(left_gap - right_gap) >= 0.04) {
          preview_side_ = (left_gap >= right_gap) ? 1 : -1;
        } else {
          preview_side_ = (in.nominal_yaw_rps >= 0.0) ? 1 : -1;
        }
      } else if (prev_clipped_inward_safe) {
        preview_side_ = (in.nominal_yaw_rps >= 0.0) ? 1 : -1;
      } else {
        const double cur_g = (preview_side_ > 0) ? left_gap : right_gap;
        const double opp_g = (preview_side_ > 0) ? right_gap : left_gap;
        const double car_w_prev = 2.0 * config_.vehicle_half_width_m;
        if (opp_g > cur_g + 0.08 || (cur_g < car_w_prev && opp_g > cur_g + 0.02)) {
          preview_side_ = -preview_side_;
        }
      }
      chosen_side = preview_side_;
      const bool sharp_curve_entry =
        (std::abs(in.nominal_yaw_rps) >= 0.65) || (std::abs(cone_y) >= 0.22);
      const double car_w_lock = 2.0 * config_.vehicle_half_width_m;
      const int curve_in_dir = (in.nominal_yaw_rps >= 0.0) ? 1 : -1;
      const double curve_outer_gap = (curve_in_dir > 0) ? right_gap : left_gap;
      const double curve_inner_gap = (curve_in_dir > 0) ? left_gap : right_gap;
      const bool sharp_outer_cone_clear =
        !curve_inner_clipped &&
        std::abs(in.nominal_yaw_rps) >= 0.80 &&
        curve_outer_gap < car_w_lock &&
        curve_inner_gap >= car_w_lock;
      const double eff_lock_dist = sharp_outer_cone_clear ?
        std::max(config_.lock_dist_m, 0.42) :
        (sharp_curve_entry ? std::min(config_.lock_dist_m, 0.28) : config_.lock_dist_m);
      const bool defer_clipped_lock =
        curve_inner_clipped && (cone_x > config_.front_overhang_m + 0.22);
      const bool normal_lock =
        (hits_ >= config_.lock_confirm_hits && cone_x <= eff_lock_dist + config_.front_overhang_m);
      const bool emerg_lock =
        (!sharp_curve_entry && valid_cone_meas && hits_ >= 1 &&
         cone_x <= config_.lock_emerg_dist_m + config_.front_overhang_m);
      if (!defer_clipped_lock && (normal_lock || emerg_lock)) {
        // Re-evaluate freshly at lock time so stale far preview cannot lock onto a narrower/impassable side.
        const double cur_g = (chosen_side > 0) ? left_gap : right_gap;
        const double opp_g = (chosen_side > 0) ? right_gap : left_gap;
        const double car_w = 2.0 * config_.vehicle_half_width_m;
        if (is_clipped_curve_inward_safe(
              curve_inner_clipped, l_proj_seen, r_proj_seen, left_gap, right_gap,
              in.nominal_yaw_rps, 0.45))
        {
          chosen_side = (in.nominal_yaw_rps >= 0.0) ? 1 : -1;
          preview_side_ = chosen_side;
        } else if (opp_g > cur_g + 0.02 || (cur_g < car_w && opp_g > cur_g + 0.01)) {
          chosen_side = -chosen_side;
          preview_side_ = chosen_side;
        } else if (std::abs(left_gap - right_gap) <= 0.05 && std::abs(in.nominal_yaw_rps) >= 0.45) {
          const int curve_in = (in.nominal_yaw_rps > 0.0) ? 1 : -1;
          const double curve_g = (curve_in > 0) ? left_gap : right_gap;
          if (curve_g >= car_w + 0.01) {
            chosen_side = curve_in;
            preview_side_ = curve_in;
          }
        }
        side_ = chosen_side;
        side_flip_votes_ = 0;
        phase_ = GroundConePhase::LOCKED;
      } else {
        phase_ = GroundConePhase::PREVIEW;
      }
    } else {
      phase_ = GroundConePhase::LOCKED;
      // Impassable-side rescue while cone is still ahead of front bumper (>0.10m):
      // if locked side proves narrower than car width and opposite corridor is wide open, flip once.
      if (cone_x > 0.06 + config_.front_overhang_m) {
        const double cur_g = (chosen_side > 0) ? left_gap : right_gap;
        const double opp_g = (chosen_side > 0) ? right_gap : left_gap;
        const double car_w = 2.0 * config_.vehicle_half_width_m;
        if (cur_g < car_w - 0.02 && opp_g >= car_w + 0.02 && opp_g > cur_g + 0.04) {
          const int needed_votes =
            (both_edges_ok && cur_g < car_w - 0.04 && opp_g >= car_w + 0.04) ? 1 : 2;
          side_flip_votes_ += 1;
          if (side_flip_votes_ >= needed_votes) {
            chosen_side = -chosen_side;
            side_ = chosen_side;
            preview_side_ = chosen_side;
            side_flip_votes_ = 0;
            rescued_side = true;
          }
        } else {
          side_flip_votes_ = 0;
        }
      } else {
        side_flip_votes_ = 0;
      }
    }

    // 7) Determine optimal lateral target y inside the hard border corridor, using delta-yaw around nominal_yaw_rps.
    const double chosen_margin = (chosen_side > 0) ? left_margin : right_margin;
    const double ld = std::clamp(std::max(0.28, cone_x), 0.28, 0.65);
    const double kappa_nom = std::clamp(
      in.nominal_yaw_rps / std::max(0.20, std::abs(in.nominal_speed_mps)), -2.2, 2.2);
    const double x_bumper = std::max(0.06, cone_x - config_.front_overhang_m);
    const double y_nom_arc = std::clamp(0.5 * kappa_nom * x_bumper * x_bumper, -0.18, 0.18);
    const double border_inset = std::max(0.06, config_.vehicle_half_width_m - 0.010);
    const double border_hard_left = y_road_left - border_inset;
    const double border_hard_right = y_road_right + border_inset;

    double y_target = y_nom_arc;
    double delta_y = 0.0;
    if (chosen_side > 0) {
      const double cone_safe = (cone_y + cone_radius_m_) + req_half_w;
      const double y_goal = std::min(cone_safe, border_hard_left);
      delta_y = std::max(0.0, y_goal - y_nom_arc);
      y_target = std::min(border_hard_left, std::max(y_nom_arc, y_goal));
    } else {
      const double cone_safe = (cone_y - cone_radius_m_) - req_half_w;
      const double y_goal = std::max(cone_safe, border_hard_right);
      delta_y = std::min(0.0, y_goal - y_nom_arc);
      y_target = std::max(border_hard_right, std::min(y_nom_arc, y_goal));
    }

    // 8) Delta-yaw residual steering + lateral-accel & squeeze speed law + lane-edge taper.
    const double lat_clear_now = (chosen_side > 0) ? (0.0 - cone_y) : (cone_y - 0.0);
    const double close_safe_lat = config_.vehicle_half_width_m + cone_radius_m_ + 0.025;
    const int curve_in_dir_ctrl = (in.nominal_yaw_rps >= 0.0) ? 1 : -1;
    const bool sharp_inner_dodge_locked =
      (phase_ == GroundConePhase::LOCKED &&
       chosen_side == curve_in_dir_ctrl &&
       std::abs(in.nominal_yaw_rps) >= 0.80 &&
       cone_x < 0.56 &&
       lat_clear_now < close_safe_lat + 0.04);
    const bool urgent_close_dodge =
      (phase_ == GroundConePhase::LOCKED && cone_x < 0.45 && lat_clear_now < close_safe_lat) ||
      sharp_inner_dodge_locked;
    const bool sharp_clipped_preview =
      (phase_ == GroundConePhase::PREVIEW && curve_inner_clipped &&
       (std::abs(in.nominal_yaw_rps) >= 0.40 || std::abs(cone_y) >= 0.24));
    const bool sharp_clipped_preview_urgent =
      sharp_clipped_preview && std::abs(in.nominal_yaw_rps) >= 0.85 && cone_x <= 0.55;

    if (phase_ == GroundConePhase::PREVIEW && !config_.preview_override_control && !sharp_clipped_preview) {
      out.phase = phase_;
      out.override_control = false;
      out.side = chosen_side;
      out.speed = in.nominal_speed_mps;
      out.yaw = in.nominal_yaw_rps;
      out.cone_x_m = cone_x;
      out.cone_y_m = cone_y;
      out.cone_r_m = cone_radius_m_;
      out.left_gap_m = left_gap;
      out.right_gap_m = right_gap;
      out.req_width_m = 2.0 * req_half_w;
      out.chosen_margin_m = chosen_margin;
      out.target_y_m = y_target;
      out.rear_rel_x_m = cone_x;
      out.reason = "preview_observing";
      last_cmd_yaw_ = in.nominal_yaw_rps;
      return out;
    }

    const double ld_ctrl =
      (phase_ == GroundConePhase::LOCKED && cone_x < 0.38) ?
      std::clamp(x_bumper + 0.08, 0.22, ld) : ld;
    const double max_delta_kappa = urgent_close_dodge ? 4.2 : 2.8;
    const double delta_kappa = std::clamp((2.0 * delta_y) / (ld_ctrl * ld_ctrl), -max_delta_kappa, max_delta_kappa);
    const double kappa_est = std::abs(kappa_nom + delta_kappa);

    const double v_lat = std::sqrt(
      config_.max_lat_accel_mps2 / std::max(0.25, kappa_est));
    const double squeeze_t = std::clamp((0.06 - chosen_margin) / 0.08, 0.0, 1.0);
    const double v_squeeze =
      config_.max_pass_speed_mps - squeeze_t * (config_.max_pass_speed_mps - config_.tight_gap_speed_mps);
    double speed_cmd = (in.nominal_speed_mps > 0.0) ?
      std::clamp(
        std::min({in.nominal_speed_mps, v_lat, v_squeeze}),
        config_.min_pass_speed_mps,
        config_.max_pass_speed_mps) :
      0.0;
    if (in.nominal_speed_mps > 0.0) {
      if (urgent_close_dodge || sharp_clipped_preview_urgent) {
        speed_cmd = std::min(speed_cmd, config_.min_pass_speed_mps);
      } else if (sharp_clipped_preview) {
        speed_cmd = std::min(speed_cmd, std::min(config_.tight_gap_speed_mps, 0.24));
      }
    }

    const double v_ctrl = std::max({
      urgent_close_dodge ? 0.38 : 0.25,
      speed_cmd,
      in.odom_speed_mps * 0.75});
    const double eff_max_delta_yaw =
      urgent_close_dodge ?
      std::max(config_.max_avoid_delta_yaw_rps, 1.45) :
      ((phase_ == GroundConePhase::LOCKED && cone_x < 0.36 && std::abs(cone_y) < 0.14) ?
        std::max(config_.max_avoid_delta_yaw_rps, 1.15) :
        config_.max_avoid_delta_yaw_rps);
    double delta_yaw = std::clamp(
      delta_kappa * v_ctrl,
      -eff_max_delta_yaw,
      eff_max_delta_yaw);
    if (phase_ == GroundConePhase::PREVIEW) {
      if (curve_inner_clipped) {
        if (sharp_clipped_preview_urgent) {
          delta_yaw = (in.nominal_yaw_rps >= 0.0 ? 1.05 : -1.05);
        } else if (sharp_clipped_preview) {
          delta_yaw = (in.nominal_yaw_rps >= 0.0 ? 0.40 : -0.40);
        } else {
          delta_yaw = 0.0;
        }
      } else {
        delta_yaw *= config_.preview_delta_scale;
      }
    }

    const double lane_err =
      (in.line_target_valid && homography_.width > 0) ?
      (in.line_target_u / static_cast<double>(homography_.width) - 0.50) :
      0.0;
    if (delta_yaw > 0.0 && lane_err > 0.14) {
      delta_yaw *= (1.0 - std::clamp((lane_err - 0.14) / 0.12, 0.0, 1.0));
    } else if (delta_yaw < 0.0 && lane_err < -0.14) {
      delta_yaw *= (1.0 - std::clamp((-lane_err - 0.14) / 0.12, 0.0, 1.0));
    }

    const double raw_yaw = in.nominal_yaw_rps + delta_yaw;
    const double v_eff = std::max({0.20, speed_cmd, in.odom_speed_mps});
    const double yaw_lat_cap = std::max({
      0.45,
      std::abs(in.nominal_yaw_rps),
      config_.max_lat_accel_mps2 / v_eff * 1.45});
    const double yaw_cap =
      (std::abs(lane_err) > 0.24 ||
       urgent_close_dodge ||
       sharp_clipped_preview_urgent ||
       (sharp_clipped_preview && std::abs(in.nominal_yaw_rps) >= 0.90 && cone_x <= 0.50)) ?
      config_.max_yaw_rate_rps :
      std::min(config_.max_yaw_rate_rps, yaw_lat_cap);
    const int inward_dir = urgent_close_dodge ? chosen_side : curve_in_dir_ctrl;
    const bool dodging_further_inward =
      (urgent_close_dodge || sharp_clipped_preview_urgent) &&
      ((inward_dir > 0 && raw_yaw > last_cmd_yaw_) ||
       (inward_dir < 0 && raw_yaw < last_cmd_yaw_));
    const double eff_slew_rps2 = dodging_further_inward ?
      std::max(config_.max_yaw_slew_rps2, 12.0) :
      config_.max_yaw_slew_rps2;
    const double max_step = eff_slew_rps2 * dt;
    const double yaw_cmd = std::clamp(
      std::clamp(raw_yaw, last_cmd_yaw_ - max_step, last_cmd_yaw_ + max_step),
      -yaw_cap, yaw_cap);
    last_cmd_yaw_ = yaw_cmd;

    out.phase = phase_;
    out.override_control = true;
    out.side = chosen_side;
    out.speed = speed_cmd;
    out.yaw = yaw_cmd;
    out.cone_x_m = cone_x;
    out.cone_y_m = cone_y;
    out.cone_r_m = cone_radius_m_;
    out.left_gap_m = left_gap;
    out.right_gap_m = right_gap;
    out.req_width_m = 2.0 * req_half_w;
    out.chosen_margin_m = chosen_margin;
    out.target_y_m = y_target;
    out.rear_rel_x_m = cone_x;
    out.reason = rescued_side ? "swept_locked_rescue" :
      ((phase_ == GroundConePhase::LOCKED) ? "swept_locked" : "swept_preview");
    return out;
  }

private:
  static bool is_clipped_curve_inward_safe(
    bool curve_inner_clipped,
    bool l_proj_seen,
    bool r_proj_seen,
    double left_gap,
    double right_gap,
    double nominal_yaw_rps,
    double min_abs_yaw)
  {
    return curve_inner_clipped && std::abs(nominal_yaw_rps) >= min_abs_yaw &&
      !(r_proj_seen && nominal_yaw_rps > 0.0 && left_gap < 0.05 && right_gap > 0.28) &&
      !(l_proj_seen && nominal_yaw_rps < 0.0 && right_gap < 0.05 && left_gap > 0.28);
  }

  void clear_active_tracking(bool keep_last_cmd_yaw)
  {
    side_ = 0;
    preview_side_ = 0;
    hits_ = 0;
    clear_votes_ = 0;
    side_flip_votes_ = 0;
    cone_world_valid_ = false;
    last_lane_valid_ = false;
    rear_hold_speed_cap_mps_ = config_.max_pass_speed_mps;
    if (!keep_last_cmd_yaw) {
      last_cmd_yaw_ = 0.0;
    }
  }

  void apply_yaw_and_speed_limit(
    double raw_yaw,
    double pre_speed,
    double dt,
    double lat_cap_scale,
    bool odom_valid,
    double odom_speed_mps,
    bool recompute_speed_from_yaw,
    bool emergency_border,
    double * out_speed,
    double * out_yaw)
  {
    const double v_phys = odom_valid ? std::max(0.0, odom_speed_mps) : 0.0;
    const double v_eff = std::max({0.20, pre_speed, v_phys});
    const double yaw_lat_cap =
      std::max(0.45, (config_.max_lat_accel_mps2 * lat_cap_scale) / v_eff);
    const double yaw_cap = emergency_border ?
      config_.max_yaw_rate_rps :
      std::min(config_.max_yaw_rate_rps, yaw_lat_cap);
    const double max_step = config_.max_yaw_slew_rps2 * dt;
    const double yaw_cmd = std::clamp(
      std::clamp(raw_yaw, last_cmd_yaw_ - max_step, last_cmd_yaw_ + max_step),
      -yaw_cap, yaw_cap);
    last_cmd_yaw_ = yaw_cmd;
    *out_yaw = yaw_cmd;

    if (!recompute_speed_from_yaw) {
      *out_speed = pre_speed;
      return;
    }
    if (pre_speed <= 0.05) {
      *out_speed = pre_speed;
      return;
    }
    const double v_curv = std::max({0.20, pre_speed, 0.70 * v_phys});
    const double kappa_eff = std::abs(yaw_cmd) / v_curv;
    const double v_lat = std::sqrt(config_.max_lat_accel_mps2 / std::max(0.25, kappa_eff));
    *out_speed = std::clamp(
      std::min(pre_speed, std::max(config_.min_pass_speed_mps, v_lat)),
      config_.min_pass_speed_mps,
      config_.max_pass_speed_mps);
  }
  GroundConeConfig config_{};
  GroundHomography homography_{};

  GroundConePhase phase_{GroundConePhase::IDLE};
  int side_{0};
  int preview_side_{0};
  int hits_{0};
  int clear_votes_{0};
  int side_flip_votes_{0};

  bool cone_world_valid_{false};
  double cone_world_x_{0.0};
  double cone_world_y_{0.0};
  double cone_radius_m_{0.055};
  double last_seen_sec_{-1.0};

  bool consumed_valid_{false};
  double consumed_world_x_{0.0};
  double consumed_world_y_{0.0};

  bool last_lane_valid_{false};
  double lane_left_wx_{0.0};
  double lane_left_wy_{0.0};
  double lane_right_wx_{0.0};
  double lane_right_wy_{0.0};
  double observed_road_width_m_{0.47};

  double recovery_start_sec_{-1.0};
  double last_update_sec_{-1.0};
  double last_cmd_yaw_{0.0};
  double last_avoid_yaw_{0.0};
  double rear_hold_speed_cap_mps_{0.60};

  bool prev_raw_odom_valid_{false};
  double prev_raw_odom_x_{0.0};
  double prev_raw_odom_y_{0.0};
  double prev_raw_odom_yaw_{0.0};
  double rel_x_m_{0.0};
  double rel_y_m_{0.0};
  double rel_yaw_rad_{0.0};
};

}  // namespace line_follower

#endif  // LINE_FOLLOWER_GROUND_CONE_AVOIDANCE_HPP_
