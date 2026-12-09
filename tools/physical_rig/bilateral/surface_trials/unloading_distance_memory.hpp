#pragma once

#include <cmath>
#include <stdexcept>

namespace surface_research
{
// Continuous forgetting during unloading of the slow memory. The distance is
// fixed at the existing two-position-bin recovery band, not fitted or calibrated.
// Constant error retains the original DC convergence. No passivity guarantee.
inline double unloading_distance_memory(double free_state, double error, double previous_error)
{
  if (!std::isfinite(free_state) || !std::isfinite(error) || !std::isfinite(previous_error)) {
    throw std::invalid_argument("Finite unloading memory and raw errors required");
  }
  const double delta = error - previous_error;
  if (!std::isfinite(delta)) {throw std::invalid_argument("Unloading displacement overflow");}
  const bool unloading = (free_state > 0 && delta < 0) || (free_state < 0 && delta > 0);
  if (!unloading) {return free_state;}
  return free_state * std::exp(-std::abs(delta) / (50. / 65535.));
}
}  // namespace surface_research
