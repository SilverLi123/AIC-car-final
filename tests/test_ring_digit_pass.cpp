#include <cassert>
#include <cmath>
#include <vector>

#include "line_follower/ring_digit_pass.hpp"

using namespace line_follower::ring_digit;

int main()
{
  const Candidate left{3, 0.36, 0.67, 0.94, 0.92, 6};
  const Candidate right{8, 0.72, 0.66, 0.91, 0.89, 5};
  const Candidate clipped{7, 0.03, 0.72, 0.96, 1.0, 10};
  const Candidate unstable{8, 0.72, 0.69, 0.94, 0.62, 6};
  const Candidate later{4, 0.57, 0.79, 0.91, 0.92, 6};

  const Candidate same_class_far{3, 0.72, 0.66, 0.91, 0.89, 5};
  const Candidate same_class_near_left{3, 0.36, 0.71, 0.94, 0.92, 6};
  const Candidate same_class_near_right{3, 0.72, 0.70, 0.91, 0.89, 5};

  assert(choose({left, right, clipped}, 0.72) == 1);
  assert(choose({left, same_class_far}, 0.72) == -1);
  assert(choose({same_class_near_left, same_class_near_right}, 0.72) == 0);
  assert(choose({left, unstable}, 0.72) == -1);
  assert(choose({clipped}, 0.72) == -1);
  assert(choose({later}, 0.72) == -1);
  assert(choose({left, right, later}, 0.72) == 1);
  assert(pixel_match_error(0.35, 0.68, 0.36, 0.69) <
         pixel_match_error(0.47, 0.68, 0.36, 0.69));
  assert(!std::isfinite(pixel_match_error(0.55, 0.68, 0.36, 0.69)));
  assert(!std::isfinite(pixel_match_error(0.36, 0.59, 0.36, 0.69)));

  const GroundProjection map{
    {1.0, 0.0, -340.5, 0.0, -0.45784440290729594, 429.4079449372339,
      0.0, 8.890323406527243, -1607.002988683968},
    236.342, 438.130, 0.10, 0.65};
  assert(!map.project(340.5, 220));
  assert(!map.project(340.5, 440));
  const auto before_crossing = map.project(0.501 * 640.0, 0.713 * 480.0);
  const auto at_crossing = map.project(0.520 * 640.0, 0.727 * 480.0);
  assert(before_crossing && at_crossing);
  assert(ready_to_roll(0.713, *before_crossing));
  assert(ready_to_roll(0.727, *at_crossing));
  assert(!ready_to_roll(0.713, GroundPoint{0.040, 0.20}));
  assert(!ready_to_roll(0.693, *at_crossing));
  assert(damped_error(-0.030, 0.50) > -0.030);
  assert(std::abs(damped_error(-0.030, -4.0) + 0.10) < 1e-6);
  const auto edge = map.project(340.5, 390.0);
  assert(edge && std::abs(edge->right) < 1e-6 && edge->forward > 0.10);

  constexpr double front = 0.155;
  constexpr double rear = 0.069657;
  constexpr double margin = 0.05;
  const Pose origin{2.0, 3.0, std::acos(-1.0) / 2.0};
  Clearance clearance{origin, edge->forward + front + margin, rear};
  const double travel = edge->forward + front + rear + margin;
  assert(clearance.check(origin) == Crossing::in_progress);
  assert(clearance.check({2.0, 3.0 + travel - 0.001, origin.yaw}) == Crossing::in_progress);
  assert(clearance.check({2.0, 3.0 + travel + 0.001, origin.yaw}) == Crossing::complete);
  assert(clearance.check({2.09, 3.0 + travel + 0.001, origin.yaw}) == Crossing::off_course);
  assert(clearance.check({2.0, 3.0 + travel + 0.001, origin.yaw + 0.35}) == Crossing::off_course);
  assert(clearance.check({2.0, 3.0 - 0.05, origin.yaw}) == Crossing::off_course);
}
