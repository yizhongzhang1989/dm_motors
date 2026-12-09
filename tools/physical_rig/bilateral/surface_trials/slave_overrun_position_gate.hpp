#pragma once

#include "slave_overrun_brake.hpp"

namespace dm_motor_bilateral_control
{
// raw_error is the common-time, origin-relative qA - direction*qB BEFORE
// SpringResponse changes the references. Never substitute shaped spring error.
// The one-to-two-bin ramp is an encoding margin, not calibrated accuracy.
inline double slave_overrun_position_gate(
  double raw_error, double vb, int direction, double position_bin)
{
  if (!std::isfinite(raw_error) || !std::isfinite(vb) ||
    !std::isfinite(position_bin) || position_bin <= 0 ||
    (direction != 1 && direction != -1))
  {throw std::invalid_argument("Finite raw position error, velocity, positive bin and direction required");}
  if (vb == 0) {return 0.;}
  const double sign = vb > 0 ? 1. : -1.;
  const double lead = -sign * direction * raw_error;
  // Compare before dividing, so finite extreme inputs cannot overflow a ratio.
  if (lead <= position_bin) {return 0.;}
  if (lead - position_bin >= position_bin) {return 1.;}
  return (lead - position_bin) / position_bin;
}

inline double slave_overrun_position_brake(
  double va, double vb, int direction, double velocity_deadband,
  double raw_error, double position_bin)
{
  const double gate = slave_overrun_position_gate(raw_error, vb, direction, position_bin);
  return (1. + gate) * slave_overrun_brake(va, vb, direction, velocity_deadband);
}
// Same-observation opposition to vb is not delayed physical passivity.
}  // namespace dm_motor_bilateral_control
