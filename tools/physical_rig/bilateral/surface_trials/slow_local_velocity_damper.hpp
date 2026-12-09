#pragma once
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
namespace surface_research
{
// Model-only: add low-frequency local damping while retaining native Kd.
// Host/device delays still require closed-loop validation; not a passivity claim.
class SlowLocalVelocityDamper
{
public:
  static constexpr double coefficient=.6, torque_cap=.06, time_constant=.03;
  std::array<double,2> update(double time,double va,double vb)
  {
    const std::array<double,2> input{{va,vb}};
    if(!std::isfinite(time)||time<0.||!std::isfinite(va)||!std::isfinite(vb))
    {throw std::invalid_argument("Invalid slow local damping input");}
    if(!time_) {time_=time;previous_=input;return {};}
    const double dt=time-*time_;
    if(dt<0.||dt>.02+1e-12||(dt==0.&&input!=previous_))
    {throw std::invalid_argument("Discontinuous slow local damping clock");}
    if(dt==0.) {return output_;}
    const double alpha=-std::expm1(-dt/time_constant);
    std::array<double,2> next{},out{};
    for(size_t i=0;i<2;++i) {
      next[i]=(1.-alpha)*state_[i]+alpha*input[i];
      const double scaled=coefficient*next[i]/torque_cap;
      if(!std::isfinite(next[i])||!std::isfinite(scaled))
      {throw std::invalid_argument("Nonfinite slow local damping state");}
      out[i]=-torque_cap*std::tanh(scaled);
    }
    time_=time;previous_=input;state_=next;output_=out;
    return out;
  }
  void reset() {time_.reset();previous_={};state_={};output_={};}
private:
  std::optional<double> time_;
  std::array<double,2> previous_{},state_{},output_{};
};
}
