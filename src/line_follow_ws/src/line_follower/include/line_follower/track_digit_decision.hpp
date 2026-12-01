#ifndef LINE_FOLLOWER_TRACK_DIGIT_DECISION_HPP_
#define LINE_FOLLOWER_TRACK_DIGIT_DECISION_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace line_follower
{

struct TrackEval
{
  int digit{-1};
  double max_conf{0.0};
  double weighted_conf{0.0};
  double latest_conf{0.0};
  int label_count{0};
  int confident_label_count{0};
  double share{0.0};
  double cx{0.5};
  double cy{0.5};
  bool crossed{false};
  bool border_ready{false};
  bool approaching{false};
};

inline double compute_digit_turn_x_diff(
  double winner_cx, double last_centroid_norm_x, bool use_image_center_ref)
{
  const double ref_x = use_image_center_ref ? 0.50 : last_centroid_norm_x;
  return winner_cx - ref_x;
}

template <typename TrackT>
TrackEval evaluate_digit_track(
  const TrackT & tr,
  double y_ref,
  double y_tol,
  double cross_below,
  double border_margin_x,
  double border_early,
  double min_normal_dy_travel,
  int min_border_obs,
  double zone_gold_cy = 0.62,
  double min_vote_confidence = 0.55)
{
  std::array<double, 9> scores{};
  std::array<int, 9> counts{};
  std::array<int, 9> confident_counts{};
  std::array<double, 9> max_confs{};
  std::array<double, 9> wconf_num{};
  std::array<double, 9> wconf_den{};
  std::array<double, 9> latest_confs{};
  double total_w = 0.0;

  const size_t n = tr.obs.size();
  for (size_t i = 0; i < n; ++i) {
    const auto & o = tr.obs[i];
    if (o.digit < 1 || o.digit > 8) {
      continue;
    }
    const double age = static_cast<double>(n - 1 - i);
    const double w_rec = std::pow(0.92, age);
    const double dy_gold = (o.cy - zone_gold_cy) / 0.12;
    const double w_zone = 0.30 + 0.70 * std::exp(-0.5 * dy_gold * dy_gold);
    const double edge_dist = std::min(o.cx, 1.0 - o.cx);
    const double w_edge = (edge_dist < 0.10) ? (0.45 + 5.5 * edge_dist) : 1.0;
    const double base_w = w_rec * w_zone * w_edge;
    const double w = base_w * std::pow(std::max(0.05, o.conf), 2.0);
    scores[o.digit] += w;
    counts[o.digit] += 1;
    confident_counts[o.digit] += (o.conf >= min_vote_confidence) ? 1 : 0;
    max_confs[o.digit] = std::max(max_confs[o.digit], o.conf);
    wconf_num[o.digit] += base_w * o.conf;
    wconf_den[o.digit] += base_w;
    latest_confs[o.digit] = o.conf;
    total_w += w;
  }

  TrackEval ev{};
  int best_d = -1;
  double best_score = -1.0;
  for (int d = 1; d <= 8; ++d) {
    if (scores[d] > best_score ||
        (std::abs(scores[d] - best_score) < 1e-9 && d > best_d))
    {
      if (counts[d] > 0) {
        best_score = scores[d];
        best_d = d;
      }
    }
  }
  if (best_d < 0) {
    return ev;
  }

  ev.digit = best_d;
  ev.max_conf = max_confs[best_d];
  ev.weighted_conf = (wconf_den[best_d] > 1e-9) ? (wconf_num[best_d] / wconf_den[best_d]) : ev.max_conf;
  ev.latest_conf = latest_confs[best_d];
  ev.label_count = counts[best_d];
  ev.confident_label_count = confident_counts[best_d];
  ev.share = (total_w > 1e-9) ? (best_score / total_w) : 0.0;
  ev.cx = tr.cx;
  ev.cy = tr.cy;

  const bool valid_approach = (tr.first_cy <= y_ref + 0.08);
  const bool near_border = (tr.cx <= border_margin_x || tr.cx >= (1.0 - border_margin_x));
  const double dy_travel = tr.max_cy - tr.first_cy;

  const bool stationary_confirmed =
    (static_cast<int>(tr.obs.size()) >= 6) && (dy_travel >= 0.004);
  ev.crossed =
    valid_approach &&
    (tr.cy >= y_ref - y_tol) &&
    (tr.cy <= y_ref + cross_below) &&
    (dy_travel >= min_normal_dy_travel || stationary_confirmed);
  ev.border_ready =
    valid_approach &&
    near_border &&
    (static_cast<int>(tr.obs.size()) >= min_border_obs) &&
    (tr.cy >= y_ref - border_early) &&
    (dy_travel >= 0.005);
  ev.approaching =
    valid_approach &&
    (tr.cy >= y_ref - 0.12) &&
    (tr.cy < y_ref - y_tol);
  return ev;
}

template <typename TrackT>
bool is_counterpart_pending(
  const TrackT & tr,
  const std::vector<TrackEval> & ready,
  double y_ref,
  double cross_below,
  double min_conf)
{
  if (tr.obs.size() < 2) {
    return false;
  }
  if (tr.first_cy > y_ref + 0.08 ||
      tr.cy < y_ref - 0.14 ||
      tr.cy > y_ref + cross_below)
  {
    return false;
  }
  double max_c = 0.0;
  for (const auto & o : tr.obs) {
    max_c = std::max(max_c, o.conf);
  }
  if (max_c < min_conf) {
    return false;
  }
  for (const auto & r : ready) {
    if (std::abs(tr.cx - r.cx) < 0.15) {
      return false;
    }
  }
  return true;
}

inline TrackEval pick_winning_track(const std::vector<TrackEval> & credible)
{
  return *std::max_element(
    credible.begin(), credible.end(),
    [](const TrackEval & a, const TrackEval & b) {
      if (a.digit != b.digit) {
        return a.digit < b.digit;
      }
      // Large share difference clearly distinguishes a pure track from one flipping digits near y_ref.
      if (std::abs(a.share - b.share) > 0.05) {
        return a.share < b.share;
      }
      // When two tracks share the same top digit (e.g. rotated 3 vs 8 both predicted as 8),
      // prefer sustained recent/golden-zone confidence over noisy single-frame max_conf.
      if (std::abs(a.weighted_conf - b.weighted_conf) > 0.015) {
        return a.weighted_conf < b.weighted_conf;
      }
      if (std::abs(a.latest_conf - b.latest_conf) > 0.015) {
        return a.latest_conf < b.latest_conf;
      }
      if (std::abs(a.share - b.share) > 1e-6) {
        return a.share < b.share;
      }
      return a.max_conf < b.max_conf;
    });
}

}  // namespace line_follower

#endif  // LINE_FOLLOWER_TRACK_DIGIT_DECISION_HPP_
