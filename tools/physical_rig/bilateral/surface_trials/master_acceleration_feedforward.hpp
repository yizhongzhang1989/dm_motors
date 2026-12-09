#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research {

// Offline known-free B experiment. Uses received A velocity, never B response
// or plant truth. This is an active feedforward term, not friction estimation
// or a passivity claim. The caller retains full target encoding and guards.
class MasterAccelerationFeedforward {
 public:
  static constexpr double inertia=.0034545330159885504;
  // J * one velocity code / tau <= one torque code requires tau >= 5J.
  static constexpr double tau=.020, cap=.100, max_gap=.020;
  struct Output {double filtered_velocity{}, acceleration{}, unlimited{}, torque{};};

  Output update(double time,double velocity,double contact_weight,int direction) {
    if(!std::isfinite(time)||time<0||!std::isfinite(velocity)||std::abs(velocity)>50||
       !std::isfinite(contact_weight)||contact_weight<0||contact_weight>1||
       (direction!=1 && direction!=-1)||
       (seen_ && (time<time_||time-time_>max_gap+1e-12||
         (time==time_ && (velocity!=velocity_||contact_weight!=weight_||direction!=direction_)))))
      throw std::invalid_argument("Invalid master acceleration sample or chronology");
    if(seen_ && time==time_)return output_;
    Output next;
    // Exact propagation under the preceding held sample. No start-up impulse.
    next.filtered_velocity=seen_ ? velocity_+(output_.filtered_velocity-velocity_)*std::exp(-(time-time_)/tau) : velocity;
    next.acceleration=(velocity-next.filtered_velocity)/tau;
    next.unlimited=direction*inertia*next.acceleration;
    next.torque=(1.-contact_weight)*std::clamp(next.unlimited,-cap,cap);
    for(double x:{next.filtered_velocity,next.acceleration,next.unlimited,next.torque})
      if(!std::isfinite(x))throw std::invalid_argument("Master acceleration arithmetic overflow");
    output_=next;time_=time;velocity_=velocity;weight_=contact_weight;direction_=direction;seen_=true;
    return output_;
  }
  void reset(){*this=MasterAccelerationFeedforward();}
 private:
  bool seen_{};
  double time_{},velocity_{},weight_{};
  int direction_{};
  Output output_{};
};
} // namespace surface_research
