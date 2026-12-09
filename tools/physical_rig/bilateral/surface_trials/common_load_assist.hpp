#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research
{
// Experimental common force only; not a passivity guarantee. Both axes must
// already move in the same direction. Assistance fades without exchanged
// spring load and is zero at rest or during opposed motion. No state persists
// through neutral/STOP. Inputs are the existing acquisition-clock filters.
inline double common_load_assist(double spring, double va, double vb, double gain)
{
  if (!std::isfinite(spring) || !std::isfinite(va) || !std::isfinite(vb) ||
    !std::isfinite(gain) || gain < 0. || gain > 1.5)
  {throw std::invalid_argument("Invalid common load assistance input");}
  if (gain == 0. || va * vb <= 0.) {return 0.;}
  const double speed = std::min(std::abs(va), std::abs(vb));
  if (speed <= .02) {return 0.;}
  const double weight = std::tanh((speed - .02) / .03);
  const double effort = .06 * std::tanh(gain * std::abs(spring) / .06) * weight;
  return std::copysign(effort, va);
}
}  // namespace surface_research
