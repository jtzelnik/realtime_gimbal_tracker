#pragma once
#include <cmath>
#include <stdexcept>

namespace pan_tilt_hardware {
constexpr double kPi = 3.14159265358979323846;
constexpr double kTicksPerRadian = 4096.0 / (2.0 * kPi);
inline double ticks_to_radians(int ticks, int center, int direction) {
  return direction * (ticks - center) / kTicksPerRadian;
}
inline int radians_to_ticks(double radians, int center, int direction) {
  if (!std::isfinite(radians) || (direction != 1 && direction != -1)) {
    throw std::invalid_argument("invalid angle or direction");
  }
  return center + static_cast<int>(std::lround(direction * radians * kTicksPerRadian));
}
}  // namespace pan_tilt_hardware
