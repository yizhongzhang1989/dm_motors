#pragma once
#include "finite_loading_disturbance.hpp"
#include <deque>

namespace surface_research {
// Finite artificial C source only. Preserve the original preload/reversal
// waveform while adapting its amplitude slowly from observed opposing motion.
// No observer value directly replaces the waveform or changes AB control.
class AdaptiveLoadingAmplitude {
 public:
  static constexpr double initial=61.*20./4095., maximum=.4;
  static constexpr double rate=.040, learning_tau=1., window=.100;
  static constexpr double minimum_progress=2.*25./65535., maximum_progress=.010;
  struct Output {
    FiniteLoadingDisturbance::Output observed;
    double amplitude{},requested{},progress_a{},progress_c{},learning_target{};
    bool learning{};
    int direction{};
  };
  void reset(){*this=AdaptiveLoadingAmplitude();}
  Output update(double time,double sa,double sc,double qa,double qc,double ua,double uc,
                double elapsed,double base_torque) {
    if(!std::isfinite(elapsed) || elapsed<0 || elapsed>=26. ||
       !std::isfinite(base_torque) || std::abs(base_torque)>initial+1e-12 ||
       (seen_ && (elapsed<elapsed_ ||
         (time==time_ && (elapsed!=elapsed_ || base_torque!=base_)))))
      throw std::invalid_argument("Invalid finite loading phase or base waveform");
    auto next=*this;
    const auto observed=next.observer_.update(time,sa,sc,qa,qc,ua,uc);
    if(seen_ && time==time_)return output_;
    int direction=0;double since_transition=0.;
    if(elapsed>=1. && elapsed<5.){direction=1;since_transition=elapsed-1.;}
    else if(elapsed>=5. && elapsed<13.){direction=-1;since_transition=elapsed-5.;}
    else if(elapsed>=13. && elapsed<21.){direction=1;since_transition=elapsed-13.;}
    else if(elapsed>=23.){direction=1;since_transition=elapsed-23.;}
    // Only the preceding permission/estimate may act over the elapsed time.
    // A new direction cannot inherit learning from the preceding stroke.
    if(seen_ && output_.learning && output_.direction==direction) {
      const double dt=time-time_;
      const double change=(output_.learning_target-amplitude_)*(-std::expm1(-dt/learning_tau));
      next.amplitude_=std::clamp(amplitude_+std::clamp(change,-rate*dt,rate*dt),0.,maximum);
    }
    next.history_.push_back({time,qa,qc});
    const double cutoff=time-window;
    while(next.history_.size()>2 && next.history_[1].time<=cutoff)next.history_.pop_front();
    if(next.history_.size()>1024)throw std::invalid_argument("Loading motion history bound");
    double da=0.,dc=0.;bool covered=false;
    if(next.history_.size()>=2 && next.history_.front().time<=cutoff) {
      const auto &lo=next.history_[0];const auto &hi=next.history_[1];
      if(hi.time<cutoff || hi.time<=lo.time)throw std::invalid_argument("Loading motion bracket");
      const double fraction=(cutoff-lo.time)/(hi.time-lo.time);
      da=qa-(lo.a+fraction*(hi.a-lo.a));dc=qc-(lo.c+fraction*(hi.c-lo.c));covered=true;
    }
    const bool learn=covered && direction!=0 && since_transition>=.5 &&
      std::abs(base_torque-direction*initial)<1e-12 &&
      -direction*da>=minimum_progress && direction*dc>=minimum_progress &&
      std::abs(da)<=maximum_progress && std::abs(dc)<=maximum_progress;
    const double learning_target=std::clamp(direction*observed.raw,0.,maximum);
    // Preserve every original request exactly until amplitude really changes.
    const double requested=next.amplitude_==initial?base_torque:
      (base_torque/initial)*next.amplitude_;
    if(!std::isfinite(requested) || std::abs(requested)>maximum+1e-12)
      throw std::invalid_argument("Invalid adaptive loading output");
    next.output_={observed,next.amplitude_,requested,da,dc,learning_target,learn,direction};
    next.time_=time;next.elapsed_=elapsed;next.base_=base_torque;next.seen_=true;
    *this=next;return output_;
  }
 private:
  struct Point{double time,a,c;};
  FiniteLoadingDisturbance observer_;
  std::deque<Point> history_;
  double amplitude_{initial},time_{},elapsed_{},base_{};
  bool seen_{};
  Output output_{};
};
} // namespace surface_research
