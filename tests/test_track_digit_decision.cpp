#include <cassert>
#include <cmath>
#include <deque>
#include <iostream>
#include <vector>

#include "line_follower/track_digit_decision.hpp"

using line_follower::TrackEval;
using line_follower::compute_digit_turn_x_diff;
using line_follower::evaluate_digit_track;
using line_follower::pick_winning_track;

namespace
{

struct Obs
{
  int digit;
  double conf;
  double cx;
  double cy;
};

struct Track
{
  double cx{0.0};
  double cy{0.0};
  double first_cy{0.0};
  double max_cy{0.0};
  std::deque<Obs> obs;
};

Track make_track(const std::vector<Obs> & items, size_t max_window)
{
  Track tr;
  tr.first_cy = items.front().cy;
  for (const auto & o : items) {
    tr.cx = o.cx;
    tr.cy = o.cy;
    tr.max_cy = std::max(tr.max_cy, o.cy);
    tr.obs.push_back(o);
    while (tr.obs.size() > max_window) {
      tr.obs.pop_front();
    }
  }
  return tr;
}

void test_image_center_ref_prevents_pair2_curve_skip()
{
  // Real Pair 2 Lap 1 values: winning '7' at cx=0.26 while road centroid transiently swung left to 0.32
  const double legacy_diff = compute_digit_turn_x_diff(0.26, 0.32, false);
  assert(std::abs(legacy_diff) <= 0.06 + 1e-9);

  const double fixed_diff = compute_digit_turn_x_diff(0.26, 0.32, true);
  assert(std::abs(fixed_diff - (-0.24)) < 1e-9);
  assert(std::abs(fixed_diff) >= 0.06);
  std::cout << "[PASS] test_image_center_ref_prevents_pair2_curve_skip\n";
}

void test_pair4_lap2_rotated_3_vs_8_picks_right_8()
{
  // Recorded Lap 2 Pair 4 (t+54.20..54.72) where rotated Left '3' reads as '8' before flipping to '4'
  const std::vector<Obs> left_seq = {
    {8, 0.85, 0.42, 0.54}, {8, 0.81, 0.41, 0.54}, {8, 0.86, 0.40, 0.55},
    {8, 0.87, 0.40, 0.55}, {8, 0.54, 0.40, 0.56}, {8, 0.85, 0.39, 0.57},
    {8, 0.79, 0.39, 0.57}, {8, 0.72, 0.38, 0.58}, {8, 0.86, 0.37, 0.59},
    {8, 0.91, 0.36, 0.61}, {8, 0.72, 0.35, 0.61}, {8, 0.88, 0.34, 0.62},
    {8, 0.92, 0.33, 0.64}, {8, 0.83, 0.31, 0.66}, {8, 0.90, 0.30, 0.67},
    {4, 0.79, 0.27, 0.70}
  };
  const std::vector<Obs> right_seq = {
    {8, 0.83, 0.64, 0.54}, {8, 0.82, 0.64, 0.54}, {8, 0.85, 0.64, 0.55},
    {5, 0.69, 0.65, 0.55}, {8, 0.87, 0.65, 0.56}, {5, 0.77, 0.65, 0.57},
    {8, 0.60, 0.66, 0.57}, {8, 0.89, 0.66, 0.58}, {8, 0.91, 0.67, 0.59},
    {8, 0.92, 0.67, 0.60}, {8, 0.86, 0.68, 0.61}, {8, 0.91, 0.68, 0.62},
    {8, 0.91, 0.69, 0.64}, {8, 0.92, 0.70, 0.66}, {8, 0.90, 0.71, 0.67},
    {8, 0.92, 0.72, 0.70}
  };

  const Track left_tr = make_track(left_seq, 10);
  const Track right_tr = make_track(right_seq, 10);
  const TrackEval ev_l = evaluate_digit_track(left_tr, 0.72, 0.045, 0.14, 0.14, 0.05, 0.02, 4, 0.66);
  const TrackEval ev_r = evaluate_digit_track(right_tr, 0.72, 0.045, 0.14, 0.14, 0.05, 0.02, 4, 0.66);

  assert(ev_l.crossed && ev_r.crossed);
  const TrackEval win = pick_winning_track({ev_l, ev_r});
  assert(win.digit == 8);
  assert(win.cx > 0.65);  // Right side '8'
  std::cout << "[PASS] test_pair4_lap2_rotated_3_vs_8_picks_right_8\n";
}

void test_tied_8_without_flip_prefers_higher_weighted_conf()
{
  // Even before any '4' flip appears, sustained high-conf 8 beats oscillatory misread 8
  const std::vector<Obs> left_noisy = {
    {8, 0.72, 0.35, 0.61}, {8, 0.88, 0.34, 0.62}, {8, 0.92, 0.33, 0.64},
    {8, 0.83, 0.31, 0.66}, {8, 0.79, 0.30, 0.68}
  };
  const std::vector<Obs> right_solid = {
    {8, 0.89, 0.66, 0.61}, {8, 0.91, 0.67, 0.62}, {8, 0.92, 0.68, 0.64},
    {8, 0.92, 0.69, 0.66}, {8, 0.91, 0.70, 0.68}
  };
  const Track tr_l = make_track(left_noisy, 10);
  const Track tr_r = make_track(right_solid, 10);
  const TrackEval ev_l = evaluate_digit_track(tr_l, 0.72, 0.045, 0.14, 0.14, 0.05, 0.02, 4, 0.66);
  const TrackEval ev_r = evaluate_digit_track(tr_r, 0.72, 0.045, 0.14, 0.14, 0.05, 0.02, 4, 0.66);

  const TrackEval win = pick_winning_track({ev_l, ev_r});
  assert(win.digit == 8 && win.cx > 0.65);
  std::cout << "[PASS] test_tied_8_without_flip_prefers_higher_weighted_conf\n";
}

void test_higher_digit_always_beats_lower_digit()
{
  TrackEval low{};
  low.digit = 5;
  low.share = 1.0;
  low.weighted_conf = 0.98;
  low.max_conf = 0.99;
  low.cx = 0.25;

  TrackEval high{};
  high.digit = 7;
  high.share = 0.75;
  high.weighted_conf = 0.82;
  high.max_conf = 0.90;
  high.cx = 0.72;

  const TrackEval win = pick_winning_track({low, high});
  assert(win.digit == 7 && win.cx > 0.70);
  std::cout << "[PASS] test_higher_digit_always_beats_lower_digit\n";
}

void test_post_yellow_stationary_pair1_waits_for_counterpart_8()
{
  // Exact 171251 t+6.434..6.900 sequence after yellow_stopped_ reset:
  // Both 8 (left) and 3 (right) sit right near y_ref=0.723; at t+6.871 '3' passes dy>=0.004
  // slightly ahead of '8', while '8' is already inside the trigger band waiting on dy_travel.
  const std::vector<Obs> obs8 = {
    {8, 0.938, 0.2758, 0.6990}, {8, 0.940, 0.2758, 0.6979}, {8, 0.933, 0.2758, 0.6969},
    {8, 0.935, 0.2758, 0.6969}, {8, 0.932, 0.2758, 0.6979}, {8, 0.930, 0.2758, 0.6969},
    {8, 0.938, 0.2758, 0.6979}, {8, 0.936, 0.2742, 0.6979}, {8, 0.937, 0.2727, 0.7000},
    {8, 0.925, 0.2695, 0.7021}
  };
  const std::vector<Obs> obs3 = {
    {3, 0.934, 0.8227, 0.7052}, {3, 0.924, 0.8211, 0.7042}, {3, 0.931, 0.8211, 0.7052},
    {3, 0.923, 0.8227, 0.7042}, {3, 0.924, 0.8211, 0.7052}, {3, 0.933, 0.8219, 0.7052},
    {3, 0.923, 0.8211, 0.7042}, {3, 0.922, 0.8227, 0.7042}, {3, 0.904, 0.8250, 0.7073},
    {3, 0.907, 0.8297, 0.7115}
  };

  const Track tr8_step1 = make_track(obs8, 10);
  const Track tr3_step1 = make_track(obs3, 10);
  const TrackEval ev8_1 = evaluate_digit_track(tr8_step1, 0.723, 0.045, 0.14, 0.14, 0.05, 0.02, 4, 0.66);
  const TrackEval ev3_1 = evaluate_digit_track(tr3_step1, 0.723, 0.045, 0.14, 0.14, 0.05, 0.02, 4, 0.66);
  assert(ev3_1.crossed);
  // Even if '8' hasn't crossed yet on step1, counterpart pending check must hold for it!
  if (!ev8_1.crossed) {
    assert(line_follower::is_counterpart_pending(tr8_step1, {ev3_1}, 0.723, 0.14, 0.55));
  }

  // Next frame t+6.900: both are crossed and '8' (left) decisively wins over '3' (right)
  auto obs8_2 = obs8;
  obs8_2.push_back({8, 0.937, 0.2672, 0.7083});
  auto obs3_2 = obs3;
  obs3_2.push_back({3, 0.908, 0.8328, 0.7146});
  const TrackEval ev8_2 = evaluate_digit_track(make_track(obs8_2, 10), 0.723, 0.045, 0.14, 0.14, 0.05, 0.02, 4, 0.66);
  const TrackEval ev3_2 = evaluate_digit_track(make_track(obs3_2, 10), 0.723, 0.045, 0.14, 0.14, 0.05, 0.02, 4, 0.66);
  assert(ev8_2.crossed && ev3_2.crossed);
  const TrackEval win = pick_winning_track({ev8_2, ev3_2});
  assert(win.digit == 8 && win.cx < 0.30);
  std::cout << "[PASS] test_post_yellow_stationary_pair1_waits_for_counterpart_8\n";
}

void test_v5_pair3_early_commit_and_pair2_sweep_to_center()
{
  // Pair 3 (6 left @ 0.47, 8 right @ 0.80): both solidly tracked by cy=0.61..0.62 -> early pair ready
  const Track tr6 = make_track({
    {6, 0.90, 0.46, 0.56}, {6, 0.91, 0.46, 0.57}, {6, 0.92, 0.47, 0.58},
    {6, 0.92, 0.47, 0.60}, {6, 0.91, 0.47, 0.61}
  }, 10);
  const Track tr8 = make_track({
    {8, 0.90, 0.74, 0.57}, {8, 0.91, 0.76, 0.59}, {8, 0.92, 0.78, 0.60},
    {8, 0.91, 0.80, 0.61}, {8, 0.92, 0.82, 0.64}
  }, 10);
  const TrackEval ev6 = evaluate_digit_track(tr6, 0.67, 0.03, 0.14, 0.16, 0.09, 0.02, 3, 0.55);
  const TrackEval ev8 = evaluate_digit_track(tr8, 0.67, 0.03, 0.14, 0.16, 0.09, 0.02, 3, 0.55);
  assert(ev6.cy >= 0.67 - 0.06 - 1e-6 && ev8.cy >= 0.67 - 0.06 - 1e-6);
  assert(line_follower::is_pair_early_ready({ev6, ev8}));
  const TrackEval win = pick_winning_track({ev6, ev8});
  assert(win.digit == 8 && win.cx > 0.75);

  // Pair 2 live tracking: '7' starts right (0.78 -> yaw=-0.70 right), sweeps into center (0.55)
  // -> must zero yaw and stop turning instead of overturning off '7' to the right!
  double yaw = 0.0;
  bool centered = line_follower::compute_live_target_turn_yaw(0.70, 0.50, -1.0, 2.50, 1.45, -1.0, &yaw);
  assert(!centered && yaw < -0.40);
  centered = line_follower::compute_live_target_turn_yaw(0.55, 0.50, -1.0, 2.50, 1.45, -1.0, &yaw);
  assert(centered && std::abs(yaw) < 1e-9);
  // Swept slightly past center (0.46) must clamp to 0, never flip positive (+left)
  centered = line_follower::compute_live_target_turn_yaw(0.46, 0.50, -1.0, 2.50, 1.45, -1.0, &yaw);
  assert(centered && std::abs(yaw) < 1e-9);
  // Perspective border drift (live_cx 0.84 -> 0.92) must never amplify |yaw| above initial cap
  centered = line_follower::compute_live_target_turn_yaw(0.92, 0.50, -1.0, 2.50, 1.45, -1.0, &yaw, 0.85);
  assert(!centered && std::abs(yaw + 0.85) < 1e-9);
  std::cout << "[PASS] test_v5_pair3_early_commit_and_pair2_sweep_to_center\n";
}

}  // namespace

int main()
{
  test_image_center_ref_prevents_pair2_curve_skip();
  test_pair4_lap2_rotated_3_vs_8_picks_right_8();
  test_tied_8_without_flip_prefers_higher_weighted_conf();
  test_higher_digit_always_beats_lower_digit();
  test_post_yellow_stationary_pair1_waits_for_counterpart_8();
  test_v5_pair3_early_commit_and_pair2_sweep_to_center();
  std::cout << "ALL 6 TRACK DIGIT DECISION TESTS PASSED.\n";
  return 0;
}
