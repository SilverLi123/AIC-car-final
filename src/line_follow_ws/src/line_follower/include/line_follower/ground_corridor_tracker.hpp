#ifndef LINE_FOLLOWER_GROUND_CORRIDOR_TRACKER_HPP_
#define LINE_FOLLOWER_GROUND_CORRIDOR_TRACKER_HPP_

#include <algorithm>
#include <array>
#include <cmath>

#include "line_follower/ground_cone_avoidance.hpp"

namespace line_follower {

struct RawRoadSlice {
  double v_img{0.0};
  double left_u{0.0};
  double right_u{0.0};
  bool left_bounded{false};
  bool right_bounded{false};
  bool valid{false};
};

struct CorridorSlice {
  double x_body{0.0};
  double y_left{0.23};
  double y_right{-0.23};
  double y_center{0.0};
  double half_width{0.23};
  double confidence{0.0};
  bool both_bounded{false};
  double s_arc{0.0};
  double tx{1.0};
  double ty{0.0};
};

struct GroundCorridor {
  static constexpr size_t kMaxSlices = 12U;
  static constexpr size_t kExtSteps = 4U;
  static constexpr size_t kMaxPolyNodes = kMaxSlices + 1U + kExtSteps;

  struct PolyNode {
    double x{0.0};
    double y{0.0};
    double s{0.0};
    double tx{1.0};
    double ty{0.0};
    double hw{0.23};
    double conf{0.5};
    double seg_vx{0.0};
    double seg_vy{0.0};
    double seg_inv_len2{0.0};
    double seg_ux{1.0};
    double seg_uy{0.0};
    double seg_ds{0.0};
  };

  bool valid{false};
  double observed_road_width_m{0.46};
  double c0{0.0};
  double c1{0.0};
  double c2{0.0};
  double end_kappa{0.0};
  double x_min{0.18};
  double x_max{0.75};
  double s_obs_min{0.0};
  double s_obs_max{0.0};
  double mean_confidence{0.0};

  std::array<CorridorSlice, kMaxSlices> slices{};
  size_t num_slices{0U};

  std::array<PolyNode, kMaxPolyNodes> poly_nodes{};
  size_t poly_count{0U};

  void rebuild_polyline_cache()
  {
    poly_count = 0U;
    if (!valid || num_slices == 0U) {
      s_obs_min = 0.0;
      s_obs_max = 0.0;
      return;
    }

    const size_t n_obs = std::min(num_slices, kMaxSlices);
    s_obs_min = slices[0].s_arc;
    s_obs_max = slices[n_obs - 1U].s_arc;

    const auto & s0 = slices[0];
    const double s0_tx = (n_obs >= 3U) ? slices[1].tx : s0.tx;
    const double s0_ty = (n_obs >= 3U) ? slices[1].ty : s0.ty;
    poly_nodes[poly_count++] = {
      s0.x_body - 0.35 * s0_tx,
      s0.y_center - 0.35 * s0_ty,
      s0.s_arc - 0.35,
      s0_tx, s0_ty, s0.half_width,
      std::min(0.32, s0.confidence * 0.55)
    };
    for (size_t i = 0; i < n_obs && poly_count < kMaxPolyNodes; ++i) {
      const auto & sl = slices[i];
      poly_nodes[poly_count++] = {
        sl.x_body, sl.y_center, sl.s_arc, sl.tx, sl.ty, sl.half_width, sl.confidence};
    }

    const auto & sl_end = slices[n_obs - 1U];
    double ex = sl_end.x_body;
    double ey = sl_end.y_center;
    double es = sl_end.s_arc;
    double eth = std::atan2(sl_end.ty, sl_end.tx);
    const double ds_ext = 0.10;
    for (size_t k = 0; k < kExtSteps && poly_count < kMaxPolyNodes; ++k) {
      const double th_mid = eth + 0.5 * end_kappa * ds_ext;
      ex += ds_ext * std::cos(th_mid);
      ey += ds_ext * std::sin(th_mid);
      eth += end_kappa * ds_ext;
      es += ds_ext;
      const double fade = std::max(0.15, 1.0 - 0.28 * static_cast<double>(k + 1U));
      poly_nodes[poly_count++] = {
        ex, ey, es, std::cos(eth), std::sin(eth), sl_end.half_width,
        std::clamp(sl_end.confidence * fade, 0.15, 1.0),
        0.0, 0.0, 0.0, 1.0, 0.0, 0.0
      };
    }

    for (size_t i = 0; i + 1U < poly_count; ++i) {
      auto & a = poly_nodes[i];
      const auto & b = poly_nodes[i + 1U];
      const double vx = b.x - a.x;
      const double vy = b.y - a.y;
      const double len2 = vx * vx + vy * vy;
      if (len2 >= 1e-8) {
        const double inv_len = 1.0 / std::sqrt(len2);
        a.seg_vx = vx;
        a.seg_vy = vy;
        a.seg_inv_len2 = 1.0 / len2;
        a.seg_ux = vx * inv_len;
        a.seg_uy = vy * inv_len;
        a.seg_ds = b.s - a.s;
      } else {
        a.seg_inv_len2 = 0.0;
      }
    }
  }

  double eval_poly_center(double x_body) const
  {
    const double xc = std::clamp(x_body, -0.25, 1.15);
    return c0 + c1 * xc + c2 * xc * xc;
  }

  double center_at(double x_body) const
  {
    double yl = 0.0;
    double yr = 0.0;
    double conf = 0.0;
    bounds_at(x_body, &yl, &yr, &conf);
    return 0.5 * (yl + yr);
  }

  double curvature_at(double x_body) const
  {
    const double xc = std::clamp(x_body, -0.20, 1.10);
    const double dy = c1 + 2.0 * c2 * xc;
    const double denom = std::pow(1.0 + dy * dy, 1.5);
    return (denom > 1e-6) ? ((2.0 * c2) / denom) : 0.0;
  }

  void bounds_at(
    double x_body,
    double * out_y_left,
    double * out_y_right,
    double * out_conf = nullptr) const
  {
    if (!valid || num_slices == 0U) {
      const double hw = std::clamp(0.5 * observed_road_width_m, 0.17, 0.28);
      const double yc = valid ? eval_poly_center(x_body) : 0.0;
      if (out_y_left) *out_y_left = yc + hw;
      if (out_y_right) *out_y_right = yc - hw;
      if (out_conf) *out_conf = valid ? std::min(0.45, mean_confidence) : 0.25;
      return;
    }

    double yc = 0.0;
    double hw = std::clamp(0.5 * observed_road_width_m, 0.17, 0.28);
    double conf = mean_confidence;

    if (num_slices == 1U) {
      const double x0 = slices[0].x_body;
      yc = slices[0].y_center + (eval_poly_center(x_body) - eval_poly_center(x0));
      hw = slices[0].half_width;
      const double extrap = std::abs(x_body - x0);
      conf = slices[0].confidence * std::clamp(1.0 - extrap / 0.90, 0.25, 1.0);
    } else if (x_body <= slices[0].x_body) {
      const double x0 = slices[0].x_body;
      yc = slices[0].y_center + (eval_poly_center(x_body) - eval_poly_center(x0));
      hw = slices[0].half_width;
      const double extrap = x0 - x_body;
      conf = slices[0].confidence * std::clamp(1.0 - extrap / 0.85, 0.30, 1.0);
    } else if (x_body >= slices[num_slices - 1U].x_body) {
      const double x1 = slices[num_slices - 1U].x_body;
      yc = slices[num_slices - 1U].y_center + (eval_poly_center(x_body) - eval_poly_center(x1));
      hw = slices[num_slices - 1U].half_width;
      const double extrap = x_body - x1;
      conf = slices[num_slices - 1U].confidence * std::clamp(1.0 - extrap / 0.65, 0.25, 1.0);
    } else {
      for (size_t i = 0; i + 1U < num_slices; ++i) {
        const auto & a = slices[i];
        const auto & b = slices[i + 1U];
        if (x_body >= a.x_body && x_body <= b.x_body) {
          const double span = std::max(1e-4, b.x_body - a.x_body);
          const double t = std::clamp((x_body - a.x_body) / span, 0.0, 1.0);
          const double y_lin = a.y_center + t * (b.y_center - a.y_center);
          yc = 0.80 * y_lin + 0.20 * eval_poly_center(x_body);
          hw = a.half_width + t * (b.half_width - a.half_width);
          conf = a.confidence + t * (b.confidence - a.confidence);
          break;
        }
      }
    }

    hw = std::clamp(hw, 0.17, 0.28);
    if (out_y_left) *out_y_left = yc + hw;
    if (out_y_right) *out_y_right = yc - hw;
    if (out_conf) *out_conf = std::clamp(conf, 0.15, 1.0);
  }

  void project_point(
    double px,
    double py,
    double * out_s,
    double * out_d,
    double * out_hw,
    double * out_conf = nullptr,
    double * out_tx = nullptr,
    double * out_ty = nullptr) const
  {
    const double hw_def = std::clamp(0.5 * observed_road_width_m, 0.17, 0.28);
    if (!valid || poly_count < 2U) {
      if (out_s) *out_s = px;
      if (out_d) *out_d = py;
      if (out_hw) *out_hw = hw_def;
      if (out_conf) *out_conf = 0.25;
      if (out_tx) *out_tx = 1.0;
      if (out_ty) *out_ty = 0.0;
      return;
    }

    double best_d2 = 1e18;
    double best_s = px;
    double best_d = py;
    double best_hw = hw_def;
    double best_conf = mean_confidence;
    double best_tx = 1.0;
    double best_ty = 0.0;

    for (size_t i = 0; i + 1U < poly_count; ++i) {
      const auto & a = poly_nodes[i];
      if (a.seg_inv_len2 <= 0.0) continue;
      double t = ((px - a.x) * a.seg_vx + (py - a.y) * a.seg_vy) * a.seg_inv_len2;
      if (i > 0U && i + 2U < poly_count) {
        t = std::clamp(t, 0.0, 1.0);
      } else if (i == 0U) {
        t = std::min(1.0, t);
      } else {
        t = std::max(0.0, t);
      }
      const double qx = a.x + t * a.seg_vx;
      const double qy = a.y + t * a.seg_vy;
      const double d2 = (px - qx) * (px - qx) + (py - qy) * (py - qy);
      if (d2 < best_d2) {
        best_d2 = d2;
        const auto & b = poly_nodes[i + 1U];
        const double tc = std::clamp(t, 0.0, 1.0);
        best_s = a.s + t * a.seg_ds;
        best_d = -a.seg_uy * (px - qx) + a.seg_ux * (py - qy);
        best_hw = std::clamp(a.hw + tc * (b.hw - a.hw), 0.17, 0.28);
        best_conf = std::clamp(a.conf + tc * (b.conf - a.conf), 0.15, 1.0);
        best_tx = a.seg_ux;
        best_ty = a.seg_uy;
      }
    }

    if (out_s) *out_s = best_s;
    if (out_d) *out_d = best_d;
    if (out_hw) *out_hw = best_hw;
    if (out_conf) *out_conf = best_conf;
    if (out_tx) *out_tx = best_tx;
    if (out_ty) *out_ty = best_ty;
  }

  void point_at_s(
    double s_target,
    double d_offset,
    double * out_x,
    double * out_y,
    double * out_tx = nullptr,
    double * out_ty = nullptr) const
  {
    if (!valid || poly_count == 0U) {
      const double xc = std::clamp(s_target, -0.20, 1.15);
      const double yc = eval_poly_center(xc);
      const double dy = c1 + 2.0 * c2 * xc;
      const double inv_n = 1.0 / std::hypot(1.0, dy);
      const double tx = inv_n;
      const double ty = dy * inv_n;
      if (out_x) *out_x = xc - ty * d_offset;
      if (out_y) *out_y = yc + tx * d_offset;
      if (out_tx) *out_tx = tx;
      if (out_ty) *out_ty = ty;
      return;
    }

    if (s_target <= poly_nodes[0].s) {
      const auto & n0 = poly_nodes[0];
      const double ds = std::clamp(s_target - n0.s, -0.45, 0.0);
      const double cx = n0.x + ds * n0.tx;
      const double cy = n0.y + ds * n0.ty;
      if (out_x) *out_x = cx - n0.ty * d_offset;
      if (out_y) *out_y = cy + n0.tx * d_offset;
      if (out_tx) *out_tx = n0.tx;
      if (out_ty) *out_ty = n0.ty;
      return;
    }

    for (size_t i = 0; i + 1U < poly_count; ++i) {
      const auto & a = poly_nodes[i];
      const auto & b = poly_nodes[i + 1U];
      if (s_target <= b.s) {
        const double span = std::max(1e-4, b.s - a.s);
        const double t = std::clamp((s_target - a.s) / span, 0.0, 1.0);
        const double cx = a.x + t * (b.x - a.x);
        const double cy = a.y + t * (b.y - a.y);
        double tx = a.tx + t * (b.tx - a.tx);
        double ty = a.ty + t * (b.ty - a.ty);
        const double tn = std::hypot(tx, ty);
        if (tn > 1e-6) { tx /= tn; ty /= tn; }
        else { tx = 1.0; ty = 0.0; }
        if (out_x) *out_x = cx - ty * d_offset;
        if (out_y) *out_y = cy + tx * d_offset;
        if (out_tx) *out_tx = tx;
        if (out_ty) *out_ty = ty;
        return;
      }
    }

    const auto & nl = poly_nodes[poly_count - 1U];
    const double ds = std::clamp(s_target - nl.s, 0.0, 0.50);
    const double cx = nl.x + ds * nl.tx;
    const double cy = nl.y + ds * nl.ty;
    if (out_x) *out_x = cx - nl.ty * d_offset;
    if (out_y) *out_y = cy + nl.tx * d_offset;
    if (out_tx) *out_tx = nl.tx;
    if (out_ty) *out_ty = nl.ty;
  }
};

class GroundCorridorTracker {
public:
  GroundCorridorTracker() { reset(); }

  void set_homography(const GroundHomography & h) { homography_ = h; }
  const GroundHomography & homography() const { return homography_; }

  double observed_road_width_m() const { return observed_road_width_m_; }

  void reset()
  {
    observed_road_width_m_ = 0.46;
    two_sided_obs_hits_ = 0;
    prev_odom_valid_ = false;
    prev_odom_x_ = 0.0;
    prev_odom_y_ = 0.0;
    hist_head_ = 0U;
    for (auto & s : history_) {
      s = WorldCenterSample{};
    }
  }

  GroundCorridor update(
    double now_sec,
    bool odom_valid,
    double odom_x_m,
    double odom_y_m,
    double odom_yaw_rad,
    double front_overhang_m,
    const RawRoadSlice * raw_slices,
    size_t num_raw_slices,
    double nominal_yaw_rps,
    double nominal_speed_mps)
  {
    GroundCorridor out;
    out.observed_road_width_m = observed_road_width_m_;

    // NTP / odom discontinuity guard
    if (odom_valid) {
      if (prev_odom_valid_) {
        const double jump = std::hypot(odom_x_m - prev_odom_x_, odom_y_m - prev_odom_y_);
        if (jump > 0.45) {
          for (auto & s : history_) s = WorldCenterSample{};
        }
      }
      prev_odom_valid_ = true;
      prev_odom_x_ = odom_x_m;
      prev_odom_y_ = odom_y_m;
    } else {
      prev_odom_valid_ = false;
    }

    const double kappa_nom = std::clamp(
      nominal_yaw_rps / std::max(0.20, std::abs(nominal_speed_mps)), -2.6, 2.6);

    // 1) Project two-sided slices first so perpendicular road width EMA & prior centerline are anchored reliably.
    struct TempSlice {
      CorridorSlice cs;
      double weight;
    };
    std::array<TempSlice, 24> cand{};
    size_t n_cand = 0U;

    const double max_u_right = static_cast<double>(homography_.width) - 15.0;
    for (size_t i = 0; i < num_raw_slices && raw_slices != nullptr; ++i) {
      const auto & rs = raw_slices[i];
      if (!rs.valid) continue;
      double xl = 0.0, yl = 0.0, xr = 0.0, yr = 0.0;
      const bool l_strict = rs.left_bounded && (rs.left_u > 14.0);
      const bool r_strict = rs.right_bounded && (rs.right_u < max_u_right);
      const bool l_ok = l_strict && homography_.pixel_to_ground(rs.left_u, rs.v_img, &xl, &yl);
      const bool r_ok = r_strict && homography_.pixel_to_ground(rs.right_u, rs.v_img, &xr, &yr);
      if (l_ok && r_ok) {
        const double width_m = yl - yr;
        if (width_m >= 0.34 && width_m <= 0.92 && n_cand < cand.size()) {
          const double x_body = 0.5 * (xl + xr) + front_overhang_m;
          double slice_hw = std::clamp(0.5 * observed_road_width_m_, 0.17, 0.28);
          if (width_m <= 0.58 && (x_body <= 0.60 || two_sided_obs_hits_ == 0)) {
            const double w_clamped = std::clamp(width_m, 0.34, 0.56);
            if (two_sided_obs_hits_ == 0) {
              observed_road_width_m_ = w_clamped;
              slice_hw = 0.5 * w_clamped;
            } else {
              const bool narrow_outlier =
                (two_sided_obs_hits_ >= 3) && (w_clamped < observed_road_width_m_ - 0.05);
              const double alpha = narrow_outlier ? 0.04 : ((width_m < 0.43) ? 0.25 : 0.16);
              observed_road_width_m_ = (1.0 - alpha) * observed_road_width_m_ + alpha * w_clamped;
              slice_hw = narrow_outlier
                ? std::clamp(0.5 * observed_road_width_m_, 0.17, 0.28)
                : (0.5 * w_clamped);
            }
            two_sided_obs_hits_++;
          } else if (width_m <= observed_road_width_m_ * 1.15 &&
                     width_m >= observed_road_width_m_ - 0.05) {
            slice_hw = std::clamp(0.5 * width_m, 0.17, 0.28);
          }
          CorridorSlice cs;
          cs.x_body = x_body;
          cs.y_left = yl;
          cs.y_right = yr;
          cs.y_center = 0.5 * (yl + yr);
          cs.half_width = slice_hw;
          cs.confidence = (width_m <= 0.62) ? 1.0 : 0.88;
          cs.both_bounded = true;
          cand[n_cand++] = {cs, cs.confidence};
        }
      }
    }

    // Add fresh historical world centerline samples transformed into current rear-axle frame.
    std::array<TempSlice, 24> hist_slices{};
    size_t n_hist = 0U;
    if (odom_valid) {
      const double c_y = std::cos(odom_yaw_rad);
      const double s_y = std::sin(odom_yaw_rad);
      for (const auto & hs : history_) {
        if (!hs.valid) continue;
        const double age = now_sec - hs.stamp;
        if (age < 0.0 || age > 1.20) continue;
        const double dx = hs.wx - odom_x_m;
        const double dy = hs.wy - odom_y_m;
        const double lx = c_y * dx + s_y * dy;
        const double ly = -s_y * dx + c_y * dy;
        if (lx >= -0.15 && lx <= 0.95 && std::abs(ly) <= 0.80 && n_hist < hist_slices.size()) {
          CorridorSlice cs;
          cs.x_body = lx;
          cs.y_center = ly;
          cs.half_width = std::clamp(hs.half_width, 0.17, 0.28);
          cs.y_left = ly + cs.half_width;
          cs.y_right = ly - cs.half_width;
          cs.confidence = 0.48 * std::exp(-age / 0.80);
          cs.both_bounded = false;
          hist_slices[n_hist++] = {cs, cs.confidence};
        }
      }
    }

    // Preliminary quadratic centerline prior y_prior(x) from two-sided + historical + kappa_nom
    double p_c0 = 0.0, p_c1 = 0.0, p_c2 = 0.5 * kappa_nom;
    {
      double A[3][3] = {{0.02, 0.0, 0.0}, {0.0, 0.10, 0.0}, {0.0, 0.0, 0.08}};
      double b[3] = {0.0, 0.0, 0.08 * (0.5 * kappa_nom)};
      auto add_p = [&](double x, double y, double w) {
        const double x2 = x * x;
        const double x3 = x2 * x;
        const double x4 = x2 * x2;
        A[0][0] += w;     A[0][1] += w * x;  A[0][2] += w * x2;
        A[1][0] += w * x; A[1][1] += w * x2; A[1][2] += w * x3;
        A[2][0] += w * x2; A[2][1] += w * x3; A[2][2] += w * x4;
        b[0] += w * y;
        b[1] += w * x * y;
        b[2] += w * x2 * y;
      };
      for (size_t i = 0; i < n_cand; ++i) {
        add_p(cand[i].cs.x_body, cand[i].cs.y_center, cand[i].weight);
      }
      for (size_t i = 0; i < n_hist; ++i) {
        add_p(hist_slices[i].cs.x_body, hist_slices[i].cs.y_center, 0.45 * hist_slices[i].weight);
      }
      for (int col = 0; col < 3; ++col) {
        int piv = col;
        for (int row = col + 1; row < 3; ++row) {
          if (std::abs(A[row][col]) > std::abs(A[piv][col])) piv = row;
        }
        if (piv != col) {
          for (int k = col; k < 3; ++k) std::swap(A[col][k], A[piv][k]);
          std::swap(b[col], b[piv]);
        }
        if (std::abs(A[col][col]) < 1e-9) continue;
        for (int row = col + 1; row < 3; ++row) {
          const double f = A[row][col] / A[col][col];
          for (int k = col; k < 3; ++k) A[row][k] -= f * A[col][k];
          b[row] -= f * b[col];
        }
      }
      double sol[3] = {0.0, 0.0, 0.5 * kappa_nom};
      for (int row = 2; row >= 0; --row) {
        double s = b[row];
        for (int k = row + 1; k < 3; ++k) s -= A[row][k] * sol[k];
        if (std::abs(A[row][row]) > 1e-9) sol[row] = s / A[row][row];
      }
      p_c0 = std::clamp(sol[0], -0.40, 0.40);
      p_c1 = std::clamp(sol[1], -1.60, 1.60);
      p_c2 = std::clamp(sol[2], -2.20, 2.20);
    }
    auto eval_prior_y = [&](double x_body) {
      const double xc = std::clamp(x_body, -0.15, 1.05);
      return std::clamp(p_c0 + p_c1 * xc + p_c2 * xc * xc, -0.85, 0.85);
    };
    auto eval_prior_theta = [&](double x_body) {
      const double xc = std::clamp(x_body, 0.0, 1.05);
      const double slope = p_c1 + 2.0 * p_c2 * xc;
      return std::clamp(std::atan(slope), -1.22, 1.22);
    };

    // 2) Precompute local tangent along observed one-sided edges when two-sided slices are sparse
    struct EdgePt {
      double x{0.0};
      double y{0.0};
    };
    std::array<EdgePt, 24> left_edges{};
    std::array<EdgePt, 24> right_edges{};
    size_t n_left_edges = 0U;
    size_t n_right_edges = 0U;
    if (n_cand < 2U) {
      for (size_t i = 0; i < num_raw_slices && raw_slices != nullptr; ++i) {
        const auto & rs = raw_slices[i];
        if (!rs.valid) continue;
        double xl = 0.0, yl = 0.0, xr = 0.0, yr = 0.0;
        const bool l_strict = rs.left_bounded && (rs.left_u > 14.0);
        const bool r_strict = rs.right_bounded && (rs.right_u < max_u_right);
        const bool l_ok = l_strict && homography_.pixel_to_ground(rs.left_u, rs.v_img, &xl, &yl);
        const bool r_ok = r_strict && homography_.pixel_to_ground(rs.right_u, rs.v_img, &xr, &yr);
        if (l_ok && !r_ok && n_left_edges < left_edges.size()) {
          left_edges[n_left_edges++] = {xl + front_overhang_m, yl};
        } else if (r_ok && !l_ok && n_right_edges < right_edges.size()) {
          right_edges[n_right_edges++] = {xr + front_overhang_m, yr};
        }
      }
      auto sort_edges = [](EdgePt * pts, size_t n) {
        std::sort(pts, pts + static_cast<std::ptrdiff_t>(n),
          [](const EdgePt & a, const EdgePt & b) { return a.x < b.x; });
      };
      sort_edges(left_edges.data(), n_left_edges);
      sort_edges(right_edges.data(), n_right_edges);
    }

    auto estimate_edge_theta = [&](const EdgePt * pts, size_t n, double xe) -> double {
      const double th_prior = eval_prior_theta(xe);
      if (n < 2U) return th_prior;
      const double x_span = pts[n - 1U].x - pts[0].x;
      if (x_span < 0.10) return th_prior;
      double sw = 0.0, sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
      for (size_t i = 0; i < n; ++i) {
        const double dist = std::abs(pts[i].x - xe);
        const double wi = 1.0 / (0.04 + dist * dist);
        sw += wi;
        sx += wi * pts[i].x;
        sy += wi * pts[i].y;
        sxx += wi * pts[i].x * pts[i].x;
        sxy += wi * pts[i].x * pts[i].y;
      }
      const double den = sw * sxx - sx * sx;
      if (den <= 1e-6) return th_prior;
      const double slope = (sw * sxy - sx * sy) / den;
      const double th_edge = std::clamp(std::atan(slope), -1.15, 1.15);
      return std::clamp(0.75 * th_edge + 0.25 * th_prior, -1.15, 1.15);
    };

    // Add one-sided slices reconstructed along the perpendicular curve normal!
    const double one_sided_conf = (two_sided_obs_hits_ >= 2) ? 0.78 : 0.65;
    for (size_t i = 0; i < num_raw_slices && raw_slices != nullptr; ++i) {
      const auto & rs = raw_slices[i];
      if (!rs.valid) continue;
      double xl = 0.0, yl = 0.0, xr = 0.0, yr = 0.0;
      const bool l_strict = rs.left_bounded && (rs.left_u > 14.0);
      const bool r_strict = rs.right_bounded && (rs.right_u < max_u_right);
      const bool l_ok = l_strict && homography_.pixel_to_ground(rs.left_u, rs.v_img, &xl, &yl);
      const bool r_ok = r_strict && homography_.pixel_to_ground(rs.right_u, rs.v_img, &xr, &yr);
      if (l_ok == r_ok) continue;

      CorridorSlice cs;
      const double hw = std::clamp(0.5 * observed_road_width_m_, 0.17, 0.28);
      if (l_ok) {
        const double xe = xl + front_overhang_m;
        const double th = (n_cand < 2U && n_left_edges >= 2U)
          ? estimate_edge_theta(left_edges.data(), n_left_edges, xe)
          : eval_prior_theta(xe);
        cs.x_body = xe + std::sin(th) * hw;
        cs.y_center = yl - std::cos(th) * hw;
      } else {
        const double xe = xr + front_overhang_m;
        const double th = (n_cand < 2U && n_right_edges >= 2U)
          ? estimate_edge_theta(right_edges.data(), n_right_edges, xe)
          : eval_prior_theta(xe);
        cs.x_body = xe - std::sin(th) * hw;
        cs.y_center = yr + std::cos(th) * hw;
      }
      cs.y_left = cs.y_center + hw;
      cs.y_right = cs.y_center - hw;
      cs.half_width = hw;
      cs.both_bounded = false;

      const double prior_y = eval_prior_y(cs.x_body);
      const double dev_limit = (n_cand > 0U || n_hist > 0U) ? 0.30 : 0.40;
      if (std::abs(cs.y_center - prior_y) <= dev_limit && n_cand < cand.size()) {
        cs.confidence = one_sided_conf;
        cand[n_cand++] = {cs, one_sided_conf};
      }
    }

    // Store high-confidence current centers into world history
    if (odom_valid) {
      const double c_y = std::cos(odom_yaw_rad);
      const double s_y = std::sin(odom_yaw_rad);
      for (size_t i = 0; i < n_cand; ++i) {
        if (!cand[i].cs.both_bounded) continue;
        WorldCenterSample wcs;
        wcs.valid = true;
        wcs.stamp = now_sec;
        wcs.half_width = cand[i].cs.half_width;
        wcs.wx = odom_x_m + c_y * cand[i].cs.x_body - s_y * cand[i].cs.y_center;
        wcs.wy = odom_y_m + s_y * cand[i].cs.x_body + c_y * cand[i].cs.y_center;
        history_[hist_head_] = wcs;
        hist_head_ = (hist_head_ + 1U) % history_.size();
      }
    }

    // Fallback to historical slices near current body if current frame had zero valid slices
    if (n_cand == 0U && n_hist > 0U) {
      for (size_t i = 0; i < n_hist && n_cand < cand.size(); ++i) {
        if (hist_slices[i].cs.x_body >= 0.10) {
          cand[n_cand++] = hist_slices[i];
        }
      }
    }

    // Sort cand along progression from origin (handles steep curves cleanly too)
    std::sort(cand.begin(), cand.begin() + static_cast<std::ptrdiff_t>(n_cand),
      [](const TempSlice & a, const TempSlice & b) {
        const double ra = std::hypot(a.cs.x_body, a.cs.y_center);
        const double rb = std::hypot(b.cs.x_body, b.cs.y_center);
        if (std::abs(a.cs.x_body - b.cs.x_body) > 0.04) {
          return a.cs.x_body < b.cs.x_body;
        }
        return ra < rb;
      });

    // Continuity outlier rejection & duplicate-depth merging
    std::array<TempSlice, 24> clean{};
    size_t n_clean = 0U;
    for (size_t i = 0; i < n_cand; ++i) {
      if (n_clean > 0U) {
        const double dx = cand[i].cs.x_body - clean[n_clean - 1U].cs.x_body;
        const double dy = std::abs(cand[i].cs.y_center - clean[n_clean - 1U].cs.y_center);
        if (dx < 0.025 && dy < 0.05) {
          if (cand[i].cs.confidence > clean[n_clean - 1U].cs.confidence) {
            clean[n_clean - 1U] = cand[i];
          }
          continue;
        }
        if (dx < 0.16 && dy > 0.18) {
          if (cand[i].cs.confidence > clean[n_clean - 1U].cs.confidence) {
            clean[n_clean - 1U] = cand[i];
          }
          continue;
        }
      }
      clean[n_clean++] = cand[i];
    }

    out.num_slices = std::min(n_clean, GroundCorridor::kMaxSlices);
    double conf_sum = 0.0;
    for (size_t i = 0; i < out.num_slices; ++i) {
      out.slices[i] = clean[i].cs;
      conf_sum += clean[i].cs.confidence;
    }

    if (out.num_slices == 0U) {
      out.valid = false;
      out.c0 = 0.0;
      out.c1 = 0.0;
      out.c2 = 0.5 * kappa_nom;
      out.end_kappa = kappa_nom;
      out.observed_road_width_m = observed_road_width_m_;
      return out;
    }

    // Compute cumulative arc length s_arc and unit tangents (tx, ty) along polyline
    out.slices[0].s_arc = std::hypot(out.slices[0].x_body, out.slices[0].y_center);
    for (size_t i = 1U; i < out.num_slices; ++i) {
      const double ds = std::hypot(
        out.slices[i].x_body - out.slices[i - 1U].x_body,
        out.slices[i].y_center - out.slices[i - 1U].y_center);
      out.slices[i].s_arc = out.slices[i - 1U].s_arc + ds;
    }

    if (out.num_slices == 1U) {
      const double th = std::clamp(kappa_nom * out.slices[0].x_body, -1.0, 1.0);
      out.slices[0].tx = std::cos(th);
      out.slices[0].ty = std::sin(th);
      out.end_kappa = kappa_nom;
    } else {
      for (size_t i = 0; i < out.num_slices; ++i) {
        const size_t i0 = (i == 0U) ? 0U : (i - 1U);
        const size_t i1 = (i + 1U < out.num_slices) ? (i + 1U) : (out.num_slices - 1U);
        const double dx = out.slices[i1].x_body - out.slices[i0].x_body;
        const double dy = out.slices[i1].y_center - out.slices[i0].y_center;
        const double n = std::hypot(dx, dy);
        if (n > 1e-5) {
          out.slices[i].tx = dx / n;
          out.slices[i].ty = dy / n;
        } else {
          out.slices[i].tx = 1.0;
          out.slices[i].ty = 0.0;
        }
      }
      // Weighted linear regression of unwrapped theta(s) over far slices
      if (out.num_slices >= 3U) {
        const size_t n = out.num_slices;
        const size_t i_start = (n >= 5U) ? (n - 4U) : 0U;
        double sw = 0.0, ss = 0.0, st = 0.0, sss = 0.0, sst = 0.0;
        double prev_th = std::atan2(out.slices[i_start].ty, out.slices[i_start].tx);
        double unw_th = prev_th;
        for (size_t i = i_start; i < n; ++i) {
          double th_i = std::atan2(out.slices[i].ty, out.slices[i].tx);
          if (i > i_start) {
            double dth = th_i - prev_th;
            while (dth > 3.141592653589793) dth -= 6.283185307179586;
            while (dth < -3.141592653589793) dth += 6.283185307179586;
            unw_th += dth;
          }
          prev_th = th_i;
          const double wi = std::max(0.25, out.slices[i].confidence);
          const double si = out.slices[i].s_arc;
          sw += wi;
          ss += wi * si;
          st += wi * unw_th;
          sss += wi * si * si;
          sst += wi * si * unw_th;
        }
        const double den = sw * sss - ss * ss;
        const double s_span = out.slices[n - 1U].s_arc - out.slices[i_start].s_arc;
        const double span_trust = std::clamp((s_span - 0.10) / 0.22, 0.0, 1.0);
        const double k_fit = (den > 1e-6)
          ? std::clamp((sw * sst - ss * st) / den, -2.0, 2.0)
          : kappa_nom;
        out.end_kappa = std::clamp(
          0.70 * span_trust * k_fit + (1.0 - 0.70 * span_trust) * kappa_nom, -1.8, 1.8);
      } else {
        out.end_kappa = kappa_nom;
      }
    }

    out.valid = true;
    out.x_min = out.slices[0].x_body;
    out.x_max = out.slices[out.num_slices - 1U].x_body;
    out.mean_confidence = conf_sum / static_cast<double>(out.num_slices);
    out.observed_road_width_m = observed_road_width_m_;

    // Fit regularized weighted quadratic c0 + c1*x + c2*x^2 for compatibility bounds_at()
    double A[3][3] = {{0.01, 0.0, 0.0}, {0.0, 0.12, 0.0}, {0.0, 0.0, 0.20}};
    double b[3] = {0.0, 0.0, 0.20 * (0.5 * kappa_nom)};

    auto add_point = [&](double x, double y, double w) {
      const double x2 = x * x;
      const double x3 = x2 * x;
      const double x4 = x2 * x2;
      A[0][0] += w;       A[0][1] += w * x;  A[0][2] += w * x2;
      A[1][0] += w * x;   A[1][1] += w * x2; A[1][2] += w * x3;
      A[2][0] += w * x2;  A[2][1] += w * x3; A[2][2] += w * x4;
      b[0] += w * y;
      b[1] += w * x * y;
      b[2] += w * x2 * y;
    };

    for (size_t i = 0; i < out.num_slices; ++i) {
      add_point(out.slices[i].x_body, out.slices[i].y_center, out.slices[i].confidence);
    }
    for (size_t i = 0; i < n_hist; ++i) {
      add_point(hist_slices[i].cs.x_body, hist_slices[i].cs.y_center, 0.30 * hist_slices[i].weight);
    }

    for (int col = 0; col < 3; ++col) {
      int piv = col;
      for (int row = col + 1; row < 3; ++row) {
        if (std::abs(A[row][col]) > std::abs(A[piv][col])) piv = row;
      }
      if (piv != col) {
        for (int k = col; k < 3; ++k) std::swap(A[col][k], A[piv][k]);
        std::swap(b[col], b[piv]);
      }
      if (std::abs(A[col][col]) < 1e-9) continue;
      for (int row = col + 1; row < 3; ++row) {
        const double f = A[row][col] / A[col][col];
        for (int k = col; k < 3; ++k) A[row][k] -= f * A[col][k];
        b[row] -= f * b[col];
      }
    }
    double sol[3] = {0.0, 0.0, 0.5 * kappa_nom};
    for (int row = 2; row >= 0; --row) {
      double s = b[row];
      for (int k = row + 1; k < 3; ++k) s -= A[row][k] * sol[k];
      if (std::abs(A[row][row]) > 1e-9) sol[row] = s / A[row][row];
    }
    out.c0 = std::clamp(sol[0], -0.45, 0.45);
    out.c1 = std::clamp(sol[1], -1.60, 1.60);
    out.c2 = std::clamp(sol[2], -2.20, 2.20);
    out.rebuild_polyline_cache();
    return out;
  }

private:
  struct WorldCenterSample {
    bool valid{false};
    double stamp{0.0};
    double wx{0.0};
    double wy{0.0};
    double half_width{0.23};
  };

  GroundHomography homography_{};
  double observed_road_width_m_{0.46};
  int two_sided_obs_hits_{0};
  bool prev_odom_valid_{false};
  double prev_odom_x_{0.0};
  double prev_odom_y_{0.0};
  std::array<WorldCenterSample, 48> history_{};
  size_t hist_head_{0U};
};

}  // namespace line_follower

#endif  // LINE_FOLLOWER_GROUND_CORRIDOR_TRACKER_HPP_
