#include <cassert>
#include <iostream>
#include <vector>

#include "line_follower/red_digit_mask.hpp"

using line_follower::DigitMaskRect;
using line_follower::RawDigitDetection;
using line_follower::RedDigitMaskConfig;
using line_follower::RedDigitMaskFilter;
using line_follower::parse_digit_label;

namespace
{

void test_digit_label_parsing()
{
  assert(parse_digit_label("1") == 1);
  assert(parse_digit_label("8") == 8);
  assert(parse_digit_label("d2") == 2);
  assert(parse_digit_label("D7") == 7);
  assert(parse_digit_label("0") == -1);
  assert(parse_digit_label("9") == -1);
  assert(parse_digit_label("cone") == -1);
  assert(parse_digit_label("red") == -1);
  assert(parse_digit_label("") == -1);
  std::cout << "[PASS] test_digit_label_parsing\n";
}

void test_confidence_and_oversized_rejection()
{
  RedDigitMaskFilter filter;
  RedDigitMaskConfig cfg;
  cfg.min_confidence = 0.30;
  cfg.max_box_ratio = 0.45;
  filter.set_config(cfg);

  const std::vector<RawDigitDetection> dets{
    {"8", 0.29, 100, 260, 40, 40},   // below min_confidence
    {"8", 0.90, 50, 100, 300, 50},   // > 45% width
    {"cone", 0.95, 200, 260, 40, 40}, // non-digit label
    {"2", 0.72, 300, 280, 36, 40},   // valid
  };
  filter.update(10.0, dets, 640, 480);
  const auto active = filter.active_boxes(10.02, 640, 480);
  assert(active.size() == 1U);
  assert(active[0].x <= 300 && active[0].x + active[0].width >= 336);
  std::cout << "[PASS] test_confidence_and_oversized_rejection\n";
}

void test_asymmetric_motion_lag_padding_and_clamping()
{
  RedDigitMaskFilter filter;
  RedDigitMaskConfig cfg;
  cfg.pad_px = 12;
  cfg.pad_bottom_px = 28;
  filter.set_config(cfg);

  // Near bottom-left edge: should clamp cleanly into [0, 640] x [0, 480]
  filter.update(20.0, {{"6", 0.85, 4, 440, 40, 30}}, 640, 480);
  auto active = filter.active_boxes(20.0, 640, 480);
  assert(active.size() == 1U);
  assert(active[0].x == 0);
  assert(active[0].y == 440 - 6);
  assert(active[0].x + active[0].width == 4 + 40 + 12);
  assert(active[0].y + active[0].height == 480);

  // Interior box with taller height so 0.45*h > pad_bottom_px
  filter.reset();
  filter.update(30.0, {{"8", 0.88, 200, 240, 80, 100}}, 640, 480);
  active = filter.active_boxes(30.0, 640, 480);
  assert(active.size() == 1U);
  assert(active[0].x == 200 - 16);
  assert(active[0].y == 240 - 15);
  assert(active[0].width == 80 + 32);
  assert(active[0].height == 100 + 15 + 45);
  std::cout << "[PASS] test_asymmetric_motion_lag_padding_and_clamping\n";
}

void test_timeout_expiry_and_dedup()
{
  RedDigitMaskFilter filter;
  RedDigitMaskConfig cfg;
  cfg.timeout_sec = 0.30;
  filter.set_config(cfg);

  filter.update(100.00, {{"8", 0.90, 180, 250, 40, 40}}, 640, 480);
  // Slight motion refresh within 40px updates existing entry instead of duplicating
  filter.update(100.05, {{"8", 0.92, 185, 258, 40, 40}}, 640, 480);
  assert(filter.active_boxes(100.34, 640, 480).size() == 1U);
  // Once > 0.30s elapses without digit detection, mask expires cleanly for downstream cones
  assert(filter.active_boxes(100.36, 640, 480).empty());
  std::cout << "[PASS] test_timeout_expiry_and_dedup\n";
}

void test_clock_jump_and_reset()
{
  RedDigitMaskFilter filter;
  filter.update(50.0, {{"3", 0.80, 220, 260, 40, 40}}, 640, 480);
  assert(filter.active_boxes(50.05, 640, 480).size() == 1U);
  // Forward > 2s jump clears stale history
  filter.update(55.0, {}, 640, 480);
  assert(filter.active_boxes(55.0, 640, 480).empty());

  filter.update(60.0, {{"4", 0.80, 220, 260, 40, 40}}, 640, 480);
  // Backward clock jump
  filter.update(40.0, {}, 640, 480);
  assert(filter.active_boxes(40.0, 640, 480).empty());

  filter.update(70.0, {{"5", 0.80, 220, 260, 40, 40}}, 640, 480);
  filter.reset();
  assert(filter.active_boxes(70.01, 640, 480).empty());
  std::cout << "[PASS] test_clock_jump_and_reset\n";
}

}  // namespace

int main()
{
  test_digit_label_parsing();
  test_confidence_and_oversized_rejection();
  test_asymmetric_motion_lag_padding_and_clamping();
  test_timeout_expiry_and_dedup();
  test_clock_jump_and_reset();
  std::cout << "ALL 5 RED DIGIT MASK TESTS PASSED.\n";
  return 0;
}
