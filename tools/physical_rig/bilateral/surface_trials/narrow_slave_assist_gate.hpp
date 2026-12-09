#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Model-only active assistance. Permission is produced by the separately
// reviewed finite A-progress filter with a 0.10 Nm ceiling. Width controls only
// the smooth spring sign gate; neither this function nor B motion renews it.
// Unlike the older gate, assistance can exceed the current spring torque.
// This is not friction identification, passivity, or hardware admission.
inline std::array<double, 2> narrow_slave_assist_gate(double permission,
                                                    double spring_b) {
  constexpr double limit = .10;
  constexpr double width = .02;
  if (!std::isfinite(permission) || !std::isfinite(spring_b) ||
      std::abs(permission) > limit + 1e-12 || std::abs(spring_b) > .64 + 1e-12) {
    throw std::invalid_argument("Narrow spring gate needs bounded permission and allocated spring");
  }
  if (permission == 0.) return {0., 0.};
  const double aligned = std::copysign(1., permission) * spring_b;
  return {0., permission * std::tanh(std::max(0., aligned) / width)};
}
}  // namespace surface_research
