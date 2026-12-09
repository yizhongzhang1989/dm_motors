#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Offline candidate: retain the original extra B brake only when B leads
// along its own current motion by one to two compact-position bins. The
// native damping remains unchanged. Known contact restores the original
// brake. Less dissipation is not a closed-loop stability guarantee.
inline double catchup_brake_weight(double common_error, double velocity_b,
    int direction, double contact_weight, double position_bin) {
  if (!std::isfinite(common_error) || !std::isfinite(velocity_b) ||
      !std::isfinite(contact_weight) || !std::isfinite(position_bin) ||
      (direction != 1 && direction != -1) || contact_weight < 0. ||
      contact_weight > 1. || position_bin <= 0.)
    throw std::invalid_argument("Invalid catch-up brake inputs");
  const double sign = velocity_b > 0. ? 1. : velocity_b < 0. ? -1. : 0.;
  const double lead = -sign * direction * common_error;
  const double x = std::clamp((lead / position_bin - 1.), 0., 1.);
  const double gate = x*x*(3.-2.*x);
  return contact_weight + (1.-contact_weight)*gate;
}
} // namespace surface_research
