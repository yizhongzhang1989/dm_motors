#pragma once
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace surface_research
{
// Model-only contrast: no host low-pass filter on the extra damping path.
// The request opposes the accepted velocity difference at issue time. Transport,
// actuator lag and sampling still prevent a physical passivity guarantee.
class DirectDifferentialDamper
{
public:
  static constexpr double coefficient=3., torque_cap=.10;
  std::array<double,2> update(double time,double velocity_a,double velocity_b)
  {
    const double input=velocity_a-velocity_b;
    const double scaled=coefficient*input;
    if(!std::isfinite(time)||time<0.||!std::isfinite(velocity_a)||
      !std::isfinite(velocity_b)||!std::isfinite(input)||!std::isfinite(scaled))
    {throw std::invalid_argument("Invalid direct differential input");}
    if(!time_) {time_=time;previous_input_=input;return {0.,0.};}
    const double dt=time-*time_;
    if(dt<0.||dt>.02+1e-12||(dt==0.&&input!=previous_input_))
    {throw std::invalid_argument("Discontinuous direct differential clock");}
    if(dt==0.) {return {output_,-output_};}
    output_=-torque_cap*std::tanh(scaled/torque_cap);
    time_=time;previous_input_=input;
    return {output_,-output_};
  }
  void reset() {time_.reset();previous_input_=output_=0.;}
private:
  std::optional<double> time_;
  double previous_input_{0.},output_{0.};
};
}
