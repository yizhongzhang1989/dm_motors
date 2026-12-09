#pragma once

#include <cmath>
#include <stdexcept>
#include <string>

namespace dm_motor
{
// Thermal protection is independent of motion, source validity, and control
// mode. Both thresholds can be updated together while the motor is running.
struct ThermalLimits
{
  double mos{55}, rotor{55};

  void validate() const
  {
    for (double value : {mos, rotor}) {
      if (!std::isfinite(value) || value <= 0 || value > 255) {
        throw std::invalid_argument("Temperature thresholds must be in (0,255] degrees Celsius");
      }
    }
  }

  std::string violation(double measured_mos, double measured_rotor) const
  {
    if (measured_mos >= mos) {
      return "MOS temperature " + std::to_string(measured_mos) + " C >= " + std::to_string(mos) + " C";
    }
    if (measured_rotor >= rotor) {
      return "rotor temperature " + std::to_string(measured_rotor) + " C >= " + std::to_string(rotor) + " C";
    }
    return {};
  }
};
}  // namespace dm_motor
