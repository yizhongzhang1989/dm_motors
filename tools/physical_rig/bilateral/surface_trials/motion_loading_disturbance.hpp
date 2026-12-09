#pragma once
#include "finite_loading_disturbance.hpp"

namespace surface_research {
// The artificial source knows whether its finite plan commands movement.
// Continue observing during a hold, but hold the last compensation output:
// static motor effort cannot identify resistance independently of our own
// compensation. Source withdrawal still clears both states immediately.
class MotionLoadingDisturbance {
 public:
  using Output=FiniteLoadingDisturbance::Output;
  Output update(double time,double sa,double sc,double qa,double qc,
                double ua,double uc,bool planned_motion) {
    if(seen_ && time==time_ && planned_motion!=motion_)
      throw std::invalid_argument("Loading motion intent changed at identical time");
    auto next=*this;
    auto result=next.observer_.update(time,sa,sc,qa,qc,ua,uc);
    if(planned_motion)next.held_=result.bounded;
    result.bounded=next.held_;
    next.time_=time;next.motion_=planned_motion;next.seen_=true;
    *this=next;return result;
  }
  void reset(){*this=MotionLoadingDisturbance();}
 private:
  FiniteLoadingDisturbance observer_;
  double held_{},time_{};
  bool seen_{},motion_{};
};
} // namespace surface_research
