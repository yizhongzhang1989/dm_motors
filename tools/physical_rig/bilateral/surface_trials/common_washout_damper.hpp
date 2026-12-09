#pragma once
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
namespace surface_research
{
// Model-only common-velocity fluctuation damping. Two stable low-pass states
// give zero DC request; all delay/actuation effects still need validation.
class CommonWashoutDamper
{
public:
  static constexpr double fast_time=.03, slow_time=.30, coefficient=.6, torque_cap=.06;
  std::array<double,2> update(double time,double va,double vb)
  {
    const std::array<double,2> input{{va,vb}};
    if(!std::isfinite(time)||time<0.||!std::isfinite(va)||!std::isfinite(vb))
    {throw std::invalid_argument("Invalid common washout input");}
    if(!time_) {time_=time;previous_=input;return {};}
    const double dt=time-*time_;
    if(dt<0.||dt>.02+1e-12||(dt==0.&&input!=previous_))
    {throw std::invalid_argument("Discontinuous common washout clock");}
    if(dt==0.) {return {output_,output_};}
    const double common=.5*va+.5*vb;
    const double af=-std::expm1(-dt/fast_time),as=-std::expm1(-dt/slow_time);
    const double fast=(1.-af)*fast_+af*common,slow=(1.-as)*slow_+as*common;
    const double scaled=coefficient*(fast-slow)/torque_cap;
    if(!std::isfinite(fast)||!std::isfinite(slow)||!std::isfinite(scaled))
    {throw std::invalid_argument("Nonfinite common washout state");}
    const double out=-torque_cap*std::tanh(scaled);
    time_=time;previous_=input;fast_=fast;slow_=slow;output_=out;
    return {out,out};
  }
  void reset() {time_.reset();previous_={};fast_=slow_=output_=0.;}
private:
  std::optional<double> time_;
  std::array<double,2> previous_{};
  double fast_{0.},slow_{0.},output_{0.};
};
}
