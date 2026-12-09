#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research
{
// Resolution-margin variant of the rejected exact projection. Preserve memory
// across small measured zero crossings. This margin is not an encoder accuracy
// calibration, a stiffness-bandwidth guarantee, or a passivity guarantee.
inline double interval_spring_memory(double state, double error, double margin)
{
  if (!std::isfinite(state) || !std::isfinite(error) || !std::isfinite(margin) || margin < 0.) {
    throw std::invalid_argument("Invalid spring memory interval");
  }
  return std::clamp(state, std::min(0., error-margin), std::max(0., error+margin));
}
}  // namespace surface_research
