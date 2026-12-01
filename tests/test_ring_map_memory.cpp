#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>

#include "line_follower/fork_map_memory.hpp"
#include "line_follower/ring_map_memory.hpp"

using line_follower::ForkMapConfig;
using line_follower::ForkMapInput;
using line_follower::ForkMapMemory;
using line_follower::ForkSegment;
using line_follower::RingMapConfig;
using line_follower::RingMapMemory;
using line_follower::TrackMapInput;
using line_follower::TrackMapSnapshot;
using line_follower::TrackMapType;
using line_follower::to_track_snapshot;

namespace
{

void test_full_ring_lap_segments_and_roundabout_branches()
{
  RingMapMemory rmm;
  rmm.reset_lap(10.0, 0.0, false);

  TrackMapInput in;
  in.total_dist_m = 10.25;
  in.unwrapped_yaw_rad = 0.05;
  in.linear_speed_mps = 0.50;
  rmm.on_yellow_line(1, in.total_dist_m);
  auto snap = rmm.update(in);
  assert(snap.map_type == TrackMapType::RING);
  assert(std::strcmp(snap.segment_name, "START_CORRIDOR") == 0);

  // Pair 1 digit zone + left roundabout choice
  in.total_dist_m = 10.58;
  in.det_turn_dir = 1;
  snap = rmm.update(in);
  assert(std::strcmp(snap.segment_name, "PAIR1_DIGIT_ZONE") == 0);
  assert(snap.in_digit_zone);
  assert(std::strcmp(snap.branch_name, "R1:L|R2:UNK") == 0);

  // Roundabout 1 loop turning left
  in.det_turn_dir = 0;
  for (int i = 1; i <= 15; ++i) {
    in.total_dist_m = 10.60 + 0.08 * i;
    in.unwrapped_yaw_rad = 0.05 + 0.08 * i;
    snap = rmm.update(in);
  }
  assert(std::strcmp(snap.segment_name, "ROUNDABOUT_1_LOOP") == 0);
  assert(snap.expected_curvature_inv_m > 1.0);
  assert(snap.lost_line_recovery_hint_dir == 1);

  // Yellow 2 & Left Straight & Top Arch clockwise U-turn
  for (int i = 1; i <= 5; ++i) {
    in.total_dist_m = 11.80 + 0.20 * i;
    snap = rmm.update(in);
  }
  in.total_dist_m = 12.66;
  rmm.on_yellow_line(2, in.total_dist_m);
  for (double d = 12.85; d <= 13.45; d += 0.20) {
    in.total_dist_m = d;
    snap = rmm.update(in);
  }
  assert(std::strcmp(snap.segment_name, "LEFT_STRAIGHT") == 0);
  assert(snap.expected_curvature_inv_m < 0.25);

  for (double d = 13.60; d <= 16.05; d += 0.15) {
    in.total_dist_m = d;
    if (d >= 14.20) {
      in.unwrapped_yaw_rad -= 0.16;
    }
    snap = rmm.update(in);
  }
  assert(std::strcmp(snap.segment_name, "TOP_ARCH_UTURN") == 0);
  assert(snap.lost_line_recovery_hint_dir == -1);

  // Yellow 3 & Pair 3 & Roundabout 2 RIGHT arc
  in.total_dist_m = 16.09;
  rmm.on_yellow_line(3, in.total_dist_m);
  in.total_dist_m = 16.40;
  in.det_turn_dir = -1;
  snap = rmm.update(in);
  assert(std::strcmp(snap.segment_name, "PAIR3_DIGIT_ZONE") == 0);
  assert(std::strcmp(snap.branch_name, "R1:L|R2:R") == 0);

  // Finish approach window
  in.det_turn_dir = 0;
  for (double d = 16.65; d <= 19.66; d += 0.25) {
    in.total_dist_m = d;
    snap = rmm.update(in);
  }
  assert(std::strcmp(snap.segment_name, "FINISH_APPROACH") == 0);
  assert(snap.finish_zone_likelihood >= 0.70);
  assert(snap.dist_to_finish_m < 0.55);
  std::cout << "[PASS] test_full_ring_lap_segments_and_roundabout_branches\n";
}

void test_missing_intermediate_yellow_lines_and_ntp_jump_immunity()
{
  RingMapMemory rmm;
  rmm.reset_lap(0.0, 0.0, false);

  TrackMapInput in;
  // Simulate missing Y1/Y2/Y3 completely plus an NTP odom distance jump (+2.5m spike)
  in.total_dist_m = 0.50;
  rmm.update(in);
  in.total_dist_m = 3.00;  // +2.50m jump rejected!
  rmm.update(in);
  assert(rmm.snapshot().calibrated_lap_dist_m < 1.0);

  // Normal smooth progression to 9.50m without any intermediate yellow lines
  for (int i = 1; i <= 90; ++i) {
    in.total_dist_m += 0.10;
    in.unwrapped_yaw_rad -= 0.025;
    rmm.update(in);
  }
  const TrackMapSnapshot snap = rmm.snapshot();
  assert(std::strcmp(snap.segment_name, "FINISH_APPROACH") == 0);
  assert(snap.finish_zone_likelihood >= 0.50);
  std::cout << "[PASS] test_missing_intermediate_yellow_lines_and_ntp_jump_immunity\n";
}

void test_fork_to_track_snapshot_unified_fields()
{
  ForkMapMemory fmm;
  fmm.reset_lap(0.0, 0.0, false);
  ForkMapInput fi;
  fi.total_dist_m = 8.40;
  fi.unwrapped_yaw_rad = -2.20;
  fmm.on_yellow_line(3, 8.34);
  const auto & fs = fmm.update(fi);
  const TrackMapSnapshot ts = to_track_snapshot(fs, fmm.config());
  assert(ts.map_type == TrackMapType::FORK);
  assert(ts.finish_zone_likelihood > 0.20);
  assert(ts.dist_to_finish_m < 2.50);
  assert(ts.expected_curvature_inv_m > 0.50);
  std::cout << "[PASS] test_fork_to_track_snapshot_unified_fields\n";
}

void test_lap_reset_clears_ring_state()
{
  RingMapMemory rmm;
  rmm.reset_lap(0.0, 0.0, false);
  TrackMapInput in;
  for (int i = 1; i <= 50; ++i) {
    in.total_dist_m = 0.20 * i;
    rmm.update(in);
  }
  assert(rmm.snapshot().lap_index == 1);
  rmm.reset_lap(10.0, 0.0, true);
  assert(rmm.snapshot().lap_index == 2);
  assert(std::strcmp(rmm.snapshot().segment_name, "START_CORRIDOR") == 0);
  assert(std::strcmp(rmm.snapshot().branch_name, "R1:UNK|R2:UNK") == 0);
  assert(rmm.snapshot().calibrated_lap_dist_m == 0.0);
  std::cout << "[PASS] test_lap_reset_clears_ring_state\n";
}

}  // namespace

int main()
{
  test_full_ring_lap_segments_and_roundabout_branches();
  test_missing_intermediate_yellow_lines_and_ntp_jump_immunity();
  test_fork_to_track_snapshot_unified_fields();
  test_lap_reset_clears_ring_state();
  std::cout << "ALL 4 RING MAP MEMORY TESTS PASSED.\n";
  return 0;
}
