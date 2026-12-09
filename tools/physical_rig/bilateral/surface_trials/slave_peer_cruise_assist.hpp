#pragma once
#include <array>
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Offline candidate only. Uses the existing acquisition-clock filtered A
// velocity. This is bounded active assistance, not identified friction or a
// passivity claim. The caller must retain native encoding and admission gates.
inline std::array<double, 2> slave_peer_cruise_assist(double filtered_a, int direction)
{
  if (!std::isfinite(filtered_a) || (direction != -1 && direction != 1)) {
    throw std::invalid_argument("Peer motion assistance requires finite velocity and direction +/-1");
  }
  return {0., direction * .06 * std::tanh(filtered_a / .005)};
}
}  // namespace surface_research
