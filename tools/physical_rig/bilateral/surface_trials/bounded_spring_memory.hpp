#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research
{
// Nonlinear research hypothesis: retain slow stiffness buildup but do not keep
// slow-state error beyond the current signed error. DC stiffness is preserved;
// unloading response changes. This is not a passivity/stability guarantee.
inline double bounded_spring_memory(double state, double error)
{
  if (!std::isfinite(state) || !std::isfinite(error)) {
    throw std::invalid_argument("Nonfinite bounded spring memory");
  }
  return std::clamp(state, std::min(0., error), std::max(0., error));
}
}  // namespace surface_research
