#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace agi_x2 {

// Same post-LPF position treatment as the local simulation motor-PD input.
// Disabled unless the session explicitly selects a positive half-width.
template <std::size_t N>
void ApplyPoseLegTargetLimit(std::array<double, N>& target,
                             const std::array<double, N>& standing,
                             double half_width, double weight) {
  static_assert(N >= 12);
  if (!(half_width > 0.0) || !std::isfinite(weight) || weight <= 0.0) return;
  weight = std::min(1.0, weight);
  for (std::size_t i = 0; i < 12; ++i) {
    const double limited = standing[i] +
        std::clamp(target[i] - standing[i], -half_width, half_width);
    target[i] = weight >= 1.0 ? limited :
        target[i] + weight * (limited - target[i]);
  }
}

}  // namespace agi_x2
