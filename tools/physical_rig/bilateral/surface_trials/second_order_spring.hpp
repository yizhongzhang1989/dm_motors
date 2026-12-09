#pragma once
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include "dm_motor_bilateral_control/bilateral.hpp"

namespace surface_research {
// Diagnostic only. Replaces the slow shelf branch by two Tustin poles with
// tau/2 each. DC gain, HF gain and the low-frequency first moment are unchanged.
// This is not a passive spring or a controller/hardware stability guarantee.
class SecondOrderSpring {
 public:
  explicit SecondOrderSpring(double stiffness):ratio_(stiffness==20.?1.75:.1){
    if(stiffness!=20. && stiffness!=500.){throw std::invalid_argument("Unselected two-pole stiffness");}
  }
  double update(double input,double time,double max_gap=.020){
    if(!std::isfinite(input)||!std::isfinite(time)||time<0||!std::isfinite(max_gap)||max_gap<=0||max_gap>.020)
      {throw std::invalid_argument("Invalid two-pole spring input");}
    if(!time_){time_=time;seen_=input;return 0.;}
    const double dt=time-*time_;
    if(dt<0||dt>max_gap+1e-12||(dt==0 && input!=seen_))
      {throw std::invalid_argument("Discontinuous two-pole spring time");}
    if(dt==0){return output_;}
    const double a=dt/(2*.25),decay=(1-a)/(1+a),weight=a/(1+a);
    const double first=decay*first_+weight*(input+previous_);
    const double second=decay*second_+weight*(first+first_);
    const double output=ratio_*input+(1-ratio_)*second;
    if(!std::isfinite(first)||!std::isfinite(second)||!std::isfinite(output))
      {throw std::invalid_argument("Nonfinite two-pole spring state");}
    first_=first;second_=second;output_=output;previous_=seen_=input;time_=time;return output_;
  }
  std::array<dm_motor::Command,2> reference(
    const std::array<dm_motor::Command,2>&desired,
    const dm_motor_bilateral_control::CommonTimePositions&positions,
    const dm_motor_bilateral_control::Settings&settings){
    using namespace dm_motor_bilateral_control;
    if(settings.control_mode!=ControlMode::DifferentialTorque || settings.coupling_mode!=CouplingMode::Bilateral)
      {throw std::invalid_argument("Two-pole spring requires bilateral differential mode");}
    const double error=(positions.position[0]-desired[0].p)-settings.direction*(positions.position[1]-desired[1].p);
    const double change=update(error,positions.time,settings.feedback_age)-error;
    auto out=desired;out[0].p-=.5*change;out[1].p+=.5*settings.direction*change;return out;
  }
  void reset(){time_.reset();first_=second_=previous_=seen_=output_=0.;}
  double first()const{return first_;}
  double second()const{return second_;}
  double output()const{return output_;}
 private:
  double ratio_,first_{0},second_{0},previous_{0},seen_{0},output_{0};
  std::optional<double> time_;
};
}
