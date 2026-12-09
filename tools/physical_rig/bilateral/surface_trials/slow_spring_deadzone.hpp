#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Fixed diagnostic scale: one compact position code. This is not a calibrated
// sensor uncertainty bound. Apply only to the slow spring input; the existing
// instantaneous branch retains the raw error.
constexpr double slow_spring_deadzone_width = 25. / 65535.;

inline double slow_spring_input(double error) {
  if (!std::isfinite(error))
    throw std::invalid_argument("Finite slow spring input required");
  return std::copysign(std::max(0., std::abs(error)-slow_spring_deadzone_width), error);
}
} // namespace surface_research
