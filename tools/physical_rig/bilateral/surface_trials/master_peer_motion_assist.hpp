#pragma once
#include <array>
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Model-only bounded active assistance using the existing filtered B velocity.
// It is not measured friction, nor a passivity guarantee. In particular its
// positive small-signal slope at zero is12 Nm s/rad before delay/filter effects.
inline std::array<double, 2> master_peer_motion_assist(double filtered_b, int direction)
{
  if (!std::isfinite(filtered_b) || (direction != -1 && direction != 1)) {
    throw std::invalid_argument("Master peer assistance requires finite velocity and direction +/-1");
  }
  return {direction * .06 * std::tanh(filtered_b / .005), 0.};
}
}  // namespace surface_research
