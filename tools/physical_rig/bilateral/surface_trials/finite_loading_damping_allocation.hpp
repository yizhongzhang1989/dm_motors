#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research {

// Experimental C loader only, selected explicitly by its caller. This is not an A/B
// friction compensator, and its bounds do not imply delayed-loop stability.
// Track the existing position plan using a PI velocity loop. Both derivatives
// use causal 100 ms position filters, propagated with the preceding samples.
// Native P is removed by the caller. An explicit model-only option transfers
// damping to native D327..655 over400ms; its paired FF correction is mandatory.
// This header is not selected by the real producer. On entry,
// seed FF from one received P+FF snapshot. Keep a separate bounded integral
// and condition its update on amplitude saturation. Slew-limited proportional
// corrections must not be written back into that integral: asymmetric clipping
// of encoder steps would otherwise turn measurement quantization into a bias.
class FiniteLoadingDampingAllocation {
 public:
  static constexpr double proportional=2., integral=6., tau=.100;
  static constexpr double torque_limit=.600, torque_rate=1.;
  static constexpr double reduction_rate=5.;
  static constexpr double entry_limit=.400, begin=1., duration=26., max_age=.020;
  static constexpr int original_d_code=327, allocated_d_code=655;
  static constexpr double allocation_duration=.400;
  static constexpr double native_velocity=2047.*100./4095.-50.;
  static constexpr double direction_velocity=.005, direction_dwell=.040;
  struct Output {
    double torque{},entry_ff{},reference_velocity{},measured_velocity{},error{};
    double unlimited{};
    bool limited{};
    double integral_state{};
    int reference_direction{};
    bool reversal{};
    double integral_before_handoff{};
    int native_d_code{original_d_code};
    double allocated_damping{},allocation_ff{};
  };

  explicit FiniteLoadingDampingAllocation(bool direction_handoff=false,bool fast_reduction=false,
                                         bool native_allocation=false)
    : direction_handoff_(direction_handoff),fast_reduction_(fast_reduction),native_allocation_(native_allocation) {}

  Output update(double time,double elapsed,double snapshot_p_plus_ff,
                double sample_time,double measured_position,double reference_position) {
    for(double x:{time,elapsed,snapshot_p_plus_ff,sample_time,measured_position,reference_position})
      if(!std::isfinite(x))fail("Nonfinite velocity-servo input");
    if(withdrawn_ || time<0 || elapsed<begin || elapsed>=duration || sample_time<0 ||
       sample_time>time || time-sample_time>max_age+1e-12 ||
       std::abs(snapshot_p_plus_ff)>.8 ||
       (seen_ && (time<time_ || time-time_>max_age+1e-12 || elapsed<elapsed_ ||
          sample_time<sample_time_ || (sample_time==sample_time_ && measured_position!=measured_) ||
          (time==time_ && (elapsed!=elapsed_ || snapshot_p_plus_ff!=seed_input_ ||
             sample_time!=sample_time_ || measured_position!=measured_ || reference_position!=reference_)))))
      fail("Invalid velocity-servo phase, chronology or sample identity");
    if(seen_ && time==time_)return output_;
    auto next=*this;
    if(!seen_) {
      if(elapsed>begin+max_age+1e-12 || std::abs(snapshot_p_plus_ff)>entry_limit)
        fail("Missed or excessive velocity-servo entry");
      next.origin_m_=measured_position;next.origin_r_=reference_position;
      next.output_={snapshot_p_plus_ff,snapshot_p_plus_ff,0.,0.,0.,snapshot_p_plus_ff,false,snapshot_p_plus_ff};
    } else {
      const double dt=time-time_,a=-std::expm1(-dt/tau);
      next.filtered_m_+=a*((measured_-origin_m_)-filtered_m_);
      next.filtered_r_+=a*((reference_-origin_r_)-filtered_r_);
      const double vm=((measured_position-origin_m_)-next.filtered_m_)/tau;
      const double vr=((reference_position-origin_r_)-next.filtered_r_)/tau;
      const double error=vr-vm;
      const double increment=integral*error*dt;
      double previous_integral=output_.integral_state;
      bool reversal=false;
      if(direction_handoff_) {
        const int proposed=vr>=direction_velocity?1:vr<=-direction_velocity?-1:0;
        if(proposed==0 || proposed==direction_) {
          next.pending_direction_=0;next.direction_since_=time;
        } else {
          if(proposed!=pending_direction_) {
            next.pending_direction_=proposed;next.direction_since_=time;
          }
          if(time-next.direction_since_>=direction_dwell) {
            reversal=direction_!=0;
            next.direction_=proposed;next.pending_direction_=0;
            // This is an explicit experimental loading-source policy. No
            // integral magnitude is learned or enlarged by the handoff.
            // Requested torque still passes through the same slew limiter.
            if(reversal && previous_integral*proposed<0.)previous_integral=-previous_integral;
          }
        }
      }
      double state=std::clamp(previous_integral+increment,-torque_limit,torque_limit);
      int d_code=original_d_code;
      if(native_allocation_) {
        d_code=elapsed>=begin+allocation_duration ? allocated_d_code :
          original_d_code+static_cast<int>(std::floor((allocated_d_code-original_d_code)*(elapsed-begin)/allocation_duration));
      }
      const double allocated=(d_code-original_d_code)*5./4095.;
      // Transfer part of the filtered measured-velocity damping into native D.
      // At equal constant measured/native velocity, this cancels the additional
      // native D term including its encoded velocity target offset. PI reference
      // gain and integral remain unchanged. The ramp starts at zero allocation,
      // so the original P+FF entry snapshot and entry bound remain valid.
      const double correction=allocated*(vm-native_velocity);
      const double trial=state+proportional*error+correction;
      if((trial>torque_limit && increment>0.) || (trial<-torque_limit && increment<0.))
        state=previous_integral;
      const double unlimited=state+proportional*error+correction;
      double lo=std::max(-torque_limit,output_.torque-torque_rate*dt);
      double hi=std::min(torque_limit,output_.torque+torque_rate*dt);
      if(fast_reduction_) {
        // Only the approach to zero uses the faster rate. A sign crossing
        // consumes that time first; opposite drive can then grow at 1 Nm/s
        // for the remaining part of this interval. Keep the integral above
        // independent of output slew, including at reference handoffs.
        const double zero_time=std::abs(output_.torque)/reduction_rate;
        if(output_.torque>0.)
          lo=std::max(-torque_limit,dt<=zero_time ? output_.torque-reduction_rate*dt
                                               : -torque_rate*(dt-zero_time));
        else if(output_.torque<0.)
          hi=std::min(torque_limit,dt<=zero_time ? output_.torque+reduction_rate*dt
                                               : torque_rate*(dt-zero_time));
      }
      for(double x:{vm,vr,error,increment,state,trial,unlimited,allocated,correction,next.filtered_m_,next.filtered_r_})
        if(!std::isfinite(x))fail("Velocity-servo arithmetic overflow");
      const double requested=std::clamp(unlimited,lo,hi);
      next.output_={requested,output_.entry_ff,vr,vm,error,unlimited,requested!=unlimited,state,
        next.direction_,reversal,output_.integral_state};
      next.output_.native_d_code=d_code;next.output_.allocated_damping=allocated;next.output_.allocation_ff=correction;
    }
    next.time_=time;next.elapsed_=elapsed;next.sample_time_=sample_time;
    next.measured_=measured_position;next.reference_=reference_position;next.seed_input_=snapshot_p_plus_ff;
    next.seen_=true;*this=next;return output_;
  }

  void withdraw(){*this=FiniteLoadingDampingAllocation(direction_handoff_,fast_reduction_,native_allocation_);withdrawn_=true;}
 private:
  [[noreturn]] static void fail(const char* reason){throw std::invalid_argument(reason);}
  bool seen_{},withdrawn_{};
  bool direction_handoff_{},fast_reduction_{},native_allocation_{};
  int direction_{},pending_direction_{};
  double direction_since_{};
  double time_{},elapsed_{},sample_time_{},measured_{},reference_{},seed_input_{};
  double origin_m_{},origin_r_{},filtered_m_{},filtered_r_{};
  Output output_{};
};
} // namespace surface_research
