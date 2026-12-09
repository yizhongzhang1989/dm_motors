#pragma once
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include "dm_motor_bilateral_control/bilateral.hpp"

namespace surface_research {
// Diagnostic only. Original .5s slow shelf plus a30Nm/rad Maxwell branch
// with .04s relaxation, from accepted common-time relative positions. DC K
// is unchanged; HF stiffness is explicitly increased by30Nm/rad. No physical
// passivity or hardware stability is implied after sampling/transport/actuation.
class PositionMaxwellSpring {
 public:
  explicit PositionMaxwellSpring(double stiffness):ratio_(stiffness==20.?1.75:.1),maxwell_ratio_(30./stiffness){
    if(stiffness!=20. && stiffness!=500.){throw std::invalid_argument("Unselected position-Maxwell stiffness");}
  }
  double update(double input,double time,double max_gap=.020){
    if(!std::isfinite(input)||!std::isfinite(time)||time<0||!std::isfinite(max_gap)||max_gap<=0||max_gap>.020)
      {throw std::invalid_argument("Invalid position-Maxwell spring input");}
    if(!time_){time_=time;seen_=input;return 0.;}
    const double dt=time-*time_;
    if(dt<0||dt>max_gap+1e-12||(dt==0 && input!=seen_))
      {throw std::invalid_argument("Discontinuous position-Maxwell spring time");}
    if(dt==0){return output_;}
    const double a=dt/(2*.5),b=dt/(2*.04);
    const double first=((1-a)*first_+a*(input+previous_))/(1+a);
    const double second=((1-b)*second_+b*(input+previous_))/(1+b);
    const double output=ratio_*input+(1-ratio_)*first+maxwell_ratio_*(input-second);
    if(!std::isfinite(first)||!std::isfinite(second)||!std::isfinite(output))
      {throw std::invalid_argument("Nonfinite position-Maxwell spring state");}
    first_=first;second_=second;output_=output;previous_=seen_=input;time_=time;return output_;
  }
  std::array<dm_motor::Command,2> reference(
    const std::array<dm_motor::Command,2>&desired,
    const dm_motor_bilateral_control::CommonTimePositions&positions,
    const dm_motor_bilateral_control::Settings&settings){
    using namespace dm_motor_bilateral_control;
    if(settings.control_mode!=ControlMode::DifferentialTorque || settings.coupling_mode!=CouplingMode::Bilateral)
      {throw std::invalid_argument("Position-Maxwell spring requires bilateral differential mode");}
    const double error=(positions.position[0]-desired[0].p)-settings.direction*(positions.position[1]-desired[1].p);
    const double change=update(error,positions.time,settings.feedback_age)-error;
    auto out=desired;out[0].p-=.5*change;out[1].p+=.5*settings.direction*change;return out;
  }
  void reset(){time_.reset();first_=second_=previous_=seen_=output_=0.;}
  double first()const{return first_;}
  double second()const{return second_;}
  double output()const{return output_;}
 private:
  double ratio_,maxwell_ratio_,first_{0},second_{0},previous_{0},seen_{0},output_{0};
  std::optional<double> time_;
};
}
