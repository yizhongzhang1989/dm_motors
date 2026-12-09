#pragma once

#include <cmath>
#include <stdexcept>

namespace dm_motor_lead_follow
{
struct Settings
{
  int direction{1};
  double kp{8.0}, kd{0.5};

  void validate() const
  {
    if (direction != 1 && direction != -1) {
      throw std::invalid_argument("direction must be 1 or -1");
    }
    // Kp is a host spring coefficient; only native damping has a protocol range.
    if (!std::isfinite(kp) || kp < 0 || !std::isfinite(kd) || kd < 0 || kd > 5) {
      throw std::invalid_argument("kp must be finite and nonnegative; native kd must be 0..5");
    }
  }
};

inline double desired_position(double leader, double leader_origin, double follower_origin, int direction)
{
  const double result = follower_origin + direction * (leader - leader_origin);
  if (!std::isfinite(leader) || !std::isfinite(leader_origin) || !std::isfinite(follower_origin) ||
    !std::isfinite(result) || (direction != 1 && direction != -1))
  {
    throw std::runtime_error("Invalid follow position or coordinates");
  }
  return result;
}

inline void check_feedback(double position, double velocity, double torque, double temperature)
{
  if (!std::isfinite(position) || !std::isfinite(velocity) || !std::isfinite(torque) ||
    !std::isfinite(temperature))
  {
    throw std::runtime_error("Non-finite motor feedback");
  }
}
}  // namespace dm_motor_lead_follow
