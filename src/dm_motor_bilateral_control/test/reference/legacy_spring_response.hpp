#pragma once

#include "dm_motor_bilateral_control/bilateral.hpp"
#include <cmath>
#include <optional>
#include <stdexcept>

namespace dm_motor_bilateral_control
{
// Unity DC spring response H(s)=r+(1-r)/(1+tau*s). This changes dynamic
// impedance, not the configured static stiffness. Report r and tau explicitly.
// State advances on common acquisition time, never timer time or plant truth.
class SpringResponse
{
public:
  SpringResponse(double high_frequency_ratio, double transition_time)
  : ratio_(high_frequency_ratio), tau_(transition_time)
  {
    if (!std::isfinite(ratio_) || ratio_ <= 0 || ratio_ > 1 ||
      !std::isfinite(tau_) || tau_ <= 0 || tau_ > .5)
    {throw std::invalid_argument("Spring response requires ratio in (0,1] and time in (0,0.5] seconds");}
  }

  bool enabled() const {return ratio_ < 1;}
  double ratio() const {return ratio_;}
  double transition_time() const {return tau_;}
  double input() const {return previous_;}
  double filtered() const {return filtered_;}
  double output() const {return output_;}
  std::optional<double> time() const {return time_;}
  void reset() {time_.reset(); previous_ = filtered_ = output_ = 0;}

  double update(double error, double acquisition_time, double maximum_gap)
  {
    if (!std::isfinite(error) || !std::isfinite(acquisition_time) || acquisition_time < 0 ||
      !std::isfinite(maximum_gap) || maximum_gap <= 0)
    {throw std::invalid_argument("Invalid spring response observation");}
    if (!time_) {
      time_ = acquisition_time; previous_ = filtered_ = output_ = error;
      return output_;
    }
    const double dt = acquisition_time - *time_;
    if (dt < 0 || dt > maximum_gap + 1e-12) {
      throw std::invalid_argument("Spring response observation regressed or became stale");
    }
    if (dt == 0) {return output_;}
    const double a = dt / (2 * tau_);
    filtered_ = ((1 - a) * filtered_ + a * (error + previous_)) / (1 + a);
    output_ = ratio_ * error + (1 - ratio_) * filtered_;
    if (!std::isfinite(output_)) {throw std::runtime_error("Nonfinite spring response state");}
    previous_ = error; time_ = acquisition_time;
    return output_;
  }

  std::array<dm_motor::Command, 2> reference(
    const std::array<dm_motor::Command, 2> & desired,
    const CommonTimePositions & positions, const Settings & settings)
  {
    if (!enabled()) {return desired;}
    if (settings.control_mode != ControlMode::DifferentialTorque ||
      settings.coupling_mode != CouplingMode::Bilateral)
    {throw std::invalid_argument("Spring response requires bilateral differential torque mode");}
    const double raw = (positions.position[0] - desired[0].p) -
      settings.direction * (positions.position[1] - desired[1].p);
    const double change = update(raw, positions.time, settings.feedback_age) - raw;
    auto result = desired;
    // Only the unused native position reference changes. Measured positions,
    // timestamps, velocity references, damping and friction remain intact.
    result[0].p -= .5 * change;
    result[1].p += .5 * settings.direction * change;
    return result;
  }

private:
  double ratio_, tau_;
  std::optional<double> time_;
  double previous_{0}, filtered_{0}, output_{0};
};
}  // namespace dm_motor_bilateral_control
