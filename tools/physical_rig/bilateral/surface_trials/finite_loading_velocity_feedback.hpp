#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research {

// Experimental finite C loading source, not a bilateral friction compensator.
// Add D * Q(s) * (v_reference - v_received), Q(s)=1/(1+0.1*s).
// The two position filters use exact ZOH propagation of PRECEDING inputs.
// This is bounded low-frequency velocity feedback, not an error integrator.
// Delayed sensing can still invalidate a passivity or stability claim.
class FiniteLoadingVelocityFeedback {
 public:
  static constexpr double damping=2., tau=.100, correction_limit=.100;
  static constexpr double correction_rate=1., torque_limit=.400;
  static constexpr double max_age=.020, duration=26.;
  struct Output {
    double reference_velocity{}, measured_velocity{}, desired_correction{};
    double correction{}, requested{};
    bool limited{};
  };

  void reset() {*this=FiniteLoadingVelocityFeedback();}
  void withdraw() {reset(); withdrawn_=true;}

  Output update(double time, double sample_time, double measured_position,
                double reference_position, double elapsed, double base_torque) {
    for(double x:{time,sample_time,measured_position,reference_position,elapsed,base_torque})
      if(!std::isfinite(x))fail("nonfinite input");
    if(withdrawn_ || time<0 || sample_time<0 || sample_time>time ||
       time-sample_time>max_age+1e-12 || elapsed<0 || elapsed>=duration ||
       std::abs(base_torque)>torque_limit ||
       (seen_ && (time<time_ || time-time_>max_age+1e-12 ||
          sample_time<sample_time_ || elapsed<elapsed_ ||
          (sample_time==sample_time_ && measured_position!=measured_) ||
          (time==time_ && (sample_time!=sample_time_ || measured_position!=measured_ ||
            reference_position!=reference_ || elapsed!=elapsed_ || base_torque!=base_)))))
      fail("clock, sample identity, phase or torque bound");
    if(seen_ && time==time_)return output_;
    auto next=*this;
    double vr=0.,vm=0.,applied=0.;
    if(!seen_) {
      next.origin_m_=measured_position;next.origin_r_=reference_position;
    } else {
      const double dt=time-time_;
      const double a=-std::expm1(-dt/tau);
      next.filtered_m_+=a*((measured_-origin_m_)-filtered_m_);
      next.filtered_r_+=a*((reference_-origin_r_)-filtered_r_);
      vm=((measured_position-origin_m_)-next.filtered_m_)/tau;
      vr=((reference_position-origin_r_)-next.filtered_r_)/tau;
      const double lo=std::max({-correction_limit,-torque_limit-base_torque,
                               output_.correction-correction_rate*dt});
      const double hi=std::min({correction_limit,torque_limit-base_torque,
                               output_.correction+correction_rate*dt});
      // Never silently violate the correction slew or total-FF limit.
      if(lo>hi)fail("no feasible bounded correction");
      applied=std::clamp(damping*(vr-vm),lo,hi);
    }
    const double desired=damping*(vr-vm),requested=base_torque+applied;
    for(double x:{vr,vm,desired,applied,requested,next.filtered_m_,next.filtered_r_})
      if(!std::isfinite(x))fail("state overflow");
    if(std::abs(requested)>torque_limit+1e-12)fail("total feedforward bound");
    next.output_={vr,vm,desired,applied,requested,applied!=desired};
    next.time_=time;next.sample_time_=sample_time;next.elapsed_=elapsed;
    next.measured_=measured_position;next.reference_=reference_position;next.base_=base_torque;
    next.seen_=true;*this=next;return output_;
  }

 private:
  [[noreturn]] static void fail(const char *reason) {throw std::invalid_argument(reason);}
  bool seen_{},withdrawn_{};
  double time_{},sample_time_{},elapsed_{},measured_{},reference_{},base_{};
  double origin_m_{},origin_r_{},filtered_m_{},filtered_r_{};
  Output output_{};
};

} // namespace surface_research
