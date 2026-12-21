#include "pose_target_limits.hpp"
#include <cassert>
#include <cstring>
#include <iostream>

int main() {
  std::array<double, 31> standing{}, original{};
  for (std::size_t i = 0; i < 31; ++i) {
    standing[i] = -.3 + .03 * i;
    original[i] = standing[i] + (i % 2 ? -2. : 2.);
  }
  auto target = original;
  agi_x2::ApplyPoseLegTargetLimit(target, standing, .7, 0.);
  assert(target == original);
  agi_x2::ApplyPoseLegTargetLimit(target, standing, -1., 1.);
  assert(target == original);
  agi_x2::ApplyPoseLegTargetLimit(target, standing, .7, .5);
  for (std::size_t i = 0; i < 31; ++i) {
    if (i < 12) assert(std::abs(std::abs(target[i]-standing[i])-1.35) < 1e-12);
    else assert(std::memcmp(&target[i], &original[i], sizeof(double)) == 0);
  }
  target = original;
  agi_x2::ApplyPoseLegTargetLimit(target, standing, .7, 1.);
  for (std::size_t i = 0; i < 31; ++i) {
    if (i < 12) assert(std::abs(target[i]-standing[i]) <= .7+1e-12);
    else assert(std::memcmp(&target[i], &original[i], sizeof(double)) == 0);
  }
  std::cout << "{\"passed\":true,\"leg_only\":true,\"disabled_passthrough\":true}\n";
}
