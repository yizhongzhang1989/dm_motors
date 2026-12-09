#pragma once

#include "dm_motor_bilateral_control/bilateral.hpp"
#include <cmath>
#include <optional>
#include <stdexcept>

namespace dm_motor_bilateral_control
{
// Common velocity only: Hc(s)=r+(1-r)/(1+tau*s), after the existing
// acquisition-time per-axis velocity filters. State advances on the steady
// controller evaluation clock, including ticks with held feedback. No position,
// spring error, angle offset or physical plant truth enters this state.
class CommonVelocityResponse
{
public:
  CommonVelocityResponse(double high_frequency_ratio = 1., double transition_time = .08)
  : ratio_(high_frequency_ratio), tau_(transition_time)
  {
    if (!std::isfinite(ratio_) || ratio_ <= 0 || ratio_ > 1 ||
      !std::isfinite(tau_) || tau_ <= 0)
    {throw std::invalid_argument("Common velocity response requires ratio in (0,1] and positive finite time");}
  }

  bool enabled() const {return ratio_ < 1;}
  double ratio() const {return ratio_;}
  double transition_time() const {return tau_;}
  void reset() {time_.reset(); previous_ = filtered_ = input_ = output_ = 0;}

  double update(double input, double control_time, double maximum_gap = .02)
  {
    if (!std::isfinite(input) || !std::isfinite(control_time) || control_time < 0 ||
      !std::isfinite(maximum_gap) || maximum_gap <= 0)
    {throw std::invalid_argument("Invalid common velocity response observation");}
    if (!enabled()) {return input;}
    if (time_) {
      const double dt = control_time - *time_;
      if (dt < 0 || dt > maximum_gap + 1e-12) {
        throw std::invalid_argument("Common velocity response clock regressed or became stale");
      }
      if (dt == 0) {return output_;}
      const double a = dt / (2 * tau_);
      filtered_ = ((1 - a) * filtered_ + a * (input + previous_)) / (1 + a);
    }
    // The slow state starts at zero, like the existing velocity reference.
    // Reset never seeds it from a position/reference or a stale velocity.
    input_ = previous_ = input; time_ = control_time;
    output_ = ratio_ * input + (1 - ratio_) * filtered_;
    if (!std::isfinite(output_)) {throw std::runtime_error("Nonfinite common velocity response state");}
    return output_;
  }

  std::array<dm_motor::Command, 2> reference(
    const std::array<dm_motor::Command, 2> & desired,
    const std::array<Sample, 2> & filtered_reference,
    const Settings & settings, double control_time)
  {
    // Ratio one bypasses all calculations, preserving the previous commands.
    if (!enabled()) {return desired;}
    if (settings.control_mode != ControlMode::DifferentialTorque ||
      settings.coupling_mode != CouplingMode::Bilateral)
    {throw std::invalid_argument("Common velocity response requires bilateral differential torque mode");}
    const double common = .5 * (filtered_reference[0].velocity +
      settings.direction * filtered_reference[1].velocity);
    const double shaped = update(common, control_time);
    const auto gains = native_gains(settings);
    const double ratio = gains.kd == 0 ? 0 : 2 * settings.coupling_damping / gains.kd;
    auto result = desired;
    result[0].v = ratio * shaped;
    result[1].v = settings.direction * ratio * shaped;
    // Native P/D, host spring, friction and position references are unchanged.
    return result;
  }

  double input() const {return input_;}
  double output() const {return output_;}
  double filtered() const {return filtered_;}
  double time() const {return time_.value_or(-1.);}

private:
  double ratio_, tau_;
  std::optional<double> time_;
  double previous_{0}, filtered_{0}, input_{0}, output_{0};
};
}  // namespace dm_motor_bilateral_control
