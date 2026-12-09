#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace surface_research {
// Model-only active assistance. A B-position displacement confirms a direction;
// neither elapsed time nor A velocity can renew it. The position reference also
// expires, so arbitrarily slow drift cannot accumulate indefinitely. This is not
// a passivity guarantee: sufficiently large repeated B motion can renew energy.
class MasterProgressHold {
 public:
  static constexpr double limit=.06, progress=.002, hold=.300, tau=.030, max_gap=.020;

  void reset() {*this=MasterProgressHold();}
  double output() const {return output_;}
  double last_event() const {return event_time_;}
  std::uint64_t events() const {return events_;}

  std::array<double,2> update(double time,double position_b,int direction)
  {
    if(!std::isfinite(time)||time<0.||!std::isfinite(position_b)||
       (direction!=1 && direction!=-1)) {
      throw std::invalid_argument("Progress assistance requires finite time/position and direction +/-1");
    }
    if(!initialized_) {
      initialized_=true; time_=reference_time_=time;
      position_=reference_=position_b; direction_=direction;
      return {0.,0.};
    }
    const double dt=time-time_, delta=position_b-reference_;
    if(direction!=direction_||!std::isfinite(dt)||!std::isfinite(delta)||
       dt<0.||dt>max_gap+1e-12||(dt==0. && position_b!=position_)) {
      throw std::invalid_argument("Progress assistance clock, direction or displacement changed illegally");
    }
    if(dt==0.) {return {output_,0.};}
    // Advance using only the previous event. A newly observed displacement may
    // select the future target but cannot retroactively act during this dt.
    double value=output_;
    const double expiry=event_time_+hold;
    if(event_time_>=0. && time_<expiry) {
      const double driven=std::min(time,expiry)-time_;
      value+=(direction_*sign_*limit-value)*(-std::expm1(-driven/tau));
    }
    const double decay=time-std::max(time_,expiry);
    if(event_time_<0.) {value=0.;}
    else if(decay>0.) {value*=std::exp(-decay/tau);}
    output_=std::clamp(value,-limit,limit);
    if(time-reference_time_>hold+1e-12) {
      reference_=position_b; reference_time_=time;
    } else if(std::abs(delta)>=progress) {
      sign_=delta>0. ? 1 : -1;
      event_time_=time; ++events_;
      reference_=position_b; reference_time_=time;
    }
    time_=time; position_=position_b;
    return {output_,0.};
  }

 private:
  bool initialized_{false};
  int direction_{1},sign_{0};
  double time_{0.},position_{0.},reference_{0.},reference_time_{0.};
  double event_time_{-1.},output_{0.};
  std::uint64_t events_{0};
};
}  // namespace surface_research
