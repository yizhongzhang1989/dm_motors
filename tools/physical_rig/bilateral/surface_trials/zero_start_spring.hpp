#pragma once
#include "dm_motor_bilateral_control/spring_response.hpp"

namespace surface_research
{
// Only the separately selected research profile uses this entry point.
// Seed zero virtual spring memory at the first accepted common acquisition.
// The equal-time update then gives zero first spring force; subsequent calls
// use the original Tustin response, coefficients, timestamps and gap checks.
inline std::array<dm_motor::Command, 2> zero_start_reference(
  dm_motor_bilateral_control::SpringResponse & response,
  const std::array<dm_motor::Command, 2> & desired,
  const dm_motor_bilateral_control::CommonTimePositions & positions,
  const dm_motor_bilateral_control::Settings & settings)
{
  using namespace dm_motor_bilateral_control;
  if (response.parallel_enabled() || settings.control_mode != ControlMode::DifferentialTorque ||
    settings.coupling_mode != CouplingMode::Bilateral)
  {throw std::invalid_argument("Zero-start spring requires bilateral differential non-Maxwell response");}
  const double raw = (positions.position[0]-desired[0].p) -
    settings.direction*(positions.position[1]-desired[1].p);
  if (!std::isfinite(raw))
  {throw std::invalid_argument("Nonfinite zero-start spring position error");}
  if (!response.time()) {response.update(0., positions.time, settings.feedback_age);}
  const double change = response.update(raw, positions.time, settings.feedback_age)-raw;
  auto result=desired;
  result[0].p-=.5*change;
  result[1].p+=.5*settings.direction*change;
  return result;
}
}  // namespace surface_research
