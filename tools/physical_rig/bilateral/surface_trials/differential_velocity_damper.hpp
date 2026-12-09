#pragma once

#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace surface_research
{
// Model-only candidate. Filter the already filtered A/B velocity difference,
// then add equal and opposite bounded requests. Native D and DC spring gain
// stay unchanged. Delayed/filtered damping is NOT a passivity guarantee.
class DifferentialVelocityDamper
{
public:
  static constexpr double time_constant = .03;
  static constexpr double coefficient = 3.;
  static constexpr double torque_cap = .10;

  std::array<double, 2> update(double time, double velocity_a, double velocity_b)
  {
    const double input = velocity_a-velocity_b;
    if (!std::isfinite(time) || time < 0. || !std::isfinite(velocity_a) ||
      !std::isfinite(velocity_b) || !std::isfinite(input))
    {throw std::invalid_argument("Invalid differential damping input");}
    if (!time_) {
      time_=time; previous_input_=input;
      return {0., 0.};
    }
    const double dt=time-*time_;
    if (dt < 0. || dt > .02+1e-12 || (dt == 0. && input != previous_input_))
    {throw std::invalid_argument("Discontinuous differential damping clock");}
    if (dt == 0.) {return {output_, -output_};}
    const double alpha=-std::expm1(-dt/time_constant);
    const double next=(1.-alpha)*state_+alpha*input;
    const double scaled=coefficient*next;
    if (!std::isfinite(next) || !std::isfinite(scaled))
    {throw std::invalid_argument("Nonfinite differential damping state");}
    const double output=-torque_cap*std::tanh(scaled/torque_cap);
    time_=time; previous_input_=input; state_=next; output_=output;
    return {output, -output};
  }

  void reset() {time_.reset(); previous_input_=state_=output_=0.;}

private:
  std::optional<double> time_;
  double previous_input_{0.}, state_{0.}, output_{0.};
};
}  // namespace surface_research
