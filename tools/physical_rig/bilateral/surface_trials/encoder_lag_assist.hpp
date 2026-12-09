#pragma once
#include "slave_progress_hold.hpp"

namespace surface_research {
// Offline candidate only. The finite A-progress permission is inherited from
// mode25; B encoder motion alone cannot renew it. A washed-out coordinate
// difference permits assistance only in that direction. This is active
// assistance, not a physical strain estimate or a passivity guarantee.
class EncoderLagAssist {
 public:
  static constexpr double limit=.06, washout_tau=.300, response_tau=.030;
  static constexpr double deadband=.002, transition=.001, max_gap=.020;
  void reset() {*this=EncoderLagAssist();}
  double output() const {return output_;}
  double permission() const {return permission_.output();}
  double washed_difference() const {return washed_;}
  std::uint64_t events() const {return permission_.events();}

  std::array<double,2> update(double time,double position_a,
                             double output_minus_motor_b,int direction) {
    if(!std::isfinite(time)||time<0||!std::isfinite(position_a)||
       !std::isfinite(output_minus_motor_b)||(direction!=1&&direction!=-1))
      throw std::invalid_argument("Encoder assistance needs finite observations and direction +/-1");
    if(initialized_) {
      const double dt=time-time_;
      if(!std::isfinite(dt)||dt<0||dt>max_gap+1e-12||direction!=direction_||
         (dt==0&&(position_a!=position_a_||output_minus_motor_b!=previous_difference_)))
        throw std::invalid_argument("Encoder assistance chronology or duplicate mismatch");
      if(dt==0)return {0.,output_};
    }
    // Commit only after both the inherited permission and new filter validate.
    auto next=*this;
    const double grant=next.permission_.update(time,position_a,direction)[1];
    if(!initialized_) {
      next.initialized_=true;next.direction_=direction;
      next.filtered_difference_=output_minus_motor_b;
    } else {
      const double dt=time-time_;
      next.filtered_difference_+=(previous_difference_-filtered_difference_)*
        (-std::expm1(-dt/washout_tau));
      // The newly observed difference cannot act during the preceding dt.
      next.output_+=(target_-output_)*(-std::expm1(-dt/response_tau));
    }
    next.washed_=output_minus_motor_b-next.filtered_difference_;
    const double excess=std::copysign(std::max(0.,std::abs(next.washed_)-deadband),next.washed_);
    const double requested=-limit*std::tanh(excess/transition);
    next.target_=requested*grant>0 ? std::copysign(std::min(std::abs(requested),std::abs(grant)),grant) : 0.;
    // Retain the original finite permission's magnitude and sign at every
    // call, including its expiry and reversal. No extra persistence is added.
    next.output_=next.output_*grant>0 ? std::copysign(std::min(std::abs(next.output_),std::abs(grant)),grant) : 0.;
    if(!std::isfinite(next.filtered_difference_)||!std::isfinite(next.washed_)||
       !std::isfinite(next.target_)||!std::isfinite(next.output_))
      throw std::invalid_argument("Nonfinite encoder assistance state");
    next.time_=time;next.position_a_=position_a;next.previous_difference_=output_minus_motor_b;
    *this=next;return {0.,output_};
  }
 private:
  SlaveProgressHold permission_;
  bool initialized_{false};int direction_{1};
  double time_{0},position_a_{0},previous_difference_{0},filtered_difference_{0};
  double washed_{0},target_{0},output_{0};
};
}  // namespace surface_research
