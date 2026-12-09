#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace dm_motor_bilateral_control
{
// Latest delivered midpoint velocities. Reciprocal force has zero common-mode
// component; same-sample pair power <= 0 is not a delayed passivity proof.
inline std::array<double, 2> pair_relative_brake(
  double va, double vb, int direction, double deadband)
{
  if (!std::isfinite(va) || !std::isfinite(vb) || !std::isfinite(deadband) ||
    deadband < 0 || (direction != 1 && direction != -1))
  {throw std::invalid_argument("Finite relative brake velocities, deadband and direction required");}
  const double relative = vb - direction * va;
  const double magnitude = std::min(.2, std::max(0., std::abs(relative) - deadband));
  if (magnitude == 0) {return {{0., 0.}};}
  const double tb = -std::copysign(magnitude, relative);
  return {{-direction * tb, tb}};
}
}  // namespace dm_motor_bilateral_control
