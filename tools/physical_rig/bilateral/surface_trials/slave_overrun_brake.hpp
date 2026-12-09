#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace dm_motor_bilateral_control
{
// Latest delivered, bin-centered velocities only. No plan clock or plant truth.
// Same-sample brake * vb <= 0 is not a delayed/encoded passivity guarantee.
inline double slave_overrun_brake(double va, double vb, int direction, double deadband)
{
  if (!std::isfinite(va) || !std::isfinite(vb) || !std::isfinite(deadband) ||
    deadband < 0 || (direction != 1 && direction != -1))
  {throw std::invalid_argument("Finite overrun brake velocities, deadband and direction required");}
  if (vb == 0) {return 0;}
  const double sign = vb > 0 ? 1. : -1.;
  const double following_speed = std::max(0., sign * direction * va);
  const double surplus = std::max(0., std::abs(vb) - following_speed - deadband);
  return -sign * std::min(.1, .5 * surplus);
}
}  // namespace dm_motor_bilateral_control
