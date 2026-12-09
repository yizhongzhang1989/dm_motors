#pragma once

#include <array>
#include <cmath>
#include <stdexcept>

namespace surface_research
{
// Model-only bounded B force scaling. A's spring request is unchanged, while
// B's total static spring derivative can be up to 1.5 times the base value.
// This changes force reflection and is NOT transparent friction cancellation
// or a mechanical passivity guarantee. It requires separate contact assessment.
inline std::array<double, 2> slave_spring_assist(double spring_b)
{
  if (!std::isfinite(spring_b))
  {throw std::invalid_argument("Nonfinite slave spring assistance input");}
  return {0., .06*std::tanh(.5*spring_b/.06)};
}
}  // namespace surface_research
