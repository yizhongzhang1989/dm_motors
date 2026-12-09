#pragma once
#include <cmath>
#include <optional>
#include <stdexcept>

namespace surface_research {
// Offline B-local branch only: F(s)=-D*s*q(s)/(1+tau*s).
// Position and time must come from the same accepted B feedback sample.
// Tustin state uses a captured position origin, zero initial force, and no
// reported velocity. The nominal midpoint work identity is not a physical
// passivity guarantee through quantization, holding, delay, or the inner loop.
class BLocalPositionDamper {
 public:
  static constexpr double damping=.5, tau=.016;
  double update(double position,double time) {
    if(!std::isfinite(position)||!std::isfinite(time)||time<0.)
      throw std::invalid_argument("Invalid B-local position damping observation");
    if(!time_){origin_=position;previous_position_=position;time_=time;return 0.;}
    const double dt=time-*time_;
    if(dt<0.||dt>.020+1e-12||(dt==0.&&position!=previous_position_))
      throw std::invalid_argument("Regressed, stale, or contradictory B position sample");
    if(dt==0.)return force_;
    const double relative=position-origin_,a=dt/(2.*tau);
    const double state=((1.-a)*state_+a*(relative+previous_relative_))/(1.+a);
    const double velocity=(relative-state)/tau,force=-damping*velocity;
    if(!std::isfinite(relative)||!std::isfinite(state)||!std::isfinite(velocity)||!std::isfinite(force))
      throw std::runtime_error("Nonfinite B-local damping state");
    previous_position_=position;previous_relative_=relative;state_=state;
    velocity_=velocity;force_=force;time_=time;return force_;
  }
  void reset(){time_.reset();origin_=previous_position_=previous_relative_=state_=velocity_=force_=0.;}
  double relative_position()const{return previous_relative_;}
  double state()const{return state_;}
  double velocity()const{return velocity_;}
  double force()const{return force_;}
 private:
  std::optional<double>time_;
  double origin_{0.},previous_position_{0.},previous_relative_{0.},state_{0.},velocity_{0.},force_{0.};
};
}
