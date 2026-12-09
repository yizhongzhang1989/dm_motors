#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace surface_research {
// Offline candidate, not a passivity guarantee or a friction estimate. Only A
// position renews a finite permission. No velocity threshold, B displacement,
// residual error, or elapsed time can create/renew permission. The constants
// come from the historical finite progress detector and fixed PI contrast.
class MotionGatedFreeIntegral {
 public:
  static constexpr double progress=.002, hold=.300, max_gap=.020;
  static constexpr double gain=100., limit=.2;
  struct Step {
    double integral{}, event_time{-1.};
    int motion_sign{};
    std::uint64_t events{};
    bool permitted{};
  };

  explicit MotionGatedFreeIntegral(bool clear_on_error_crossing=true)
    : clear_on_error_crossing_(clear_on_error_crossing) {}

  Step update(double time, double qa, double error, double contact_weight, int direction) {
    if (!std::isfinite(time) || time<0. || !std::isfinite(qa) ||
        !std::isfinite(error) || !std::isfinite(contact_weight) ||
        contact_weight<0. || contact_weight>1. || (direction!=1 && direction!=-1))
      throw std::invalid_argument("Invalid motion-gated integral input");
    if (seen_ && (direction!=direction_ || time<time_ || time-time_>max_gap+1e-12 ||
        (time==time_ && (qa!=qa_ || error!=error_ || contact_weight!=weight_))))
      throw std::invalid_argument("Motion-gated clock, sample or direction changed illegally");
    // Work on a copy: overflow or invalid input cannot partially change state.
    auto next=*this;
    next.advance(time,qa,error,contact_weight,direction);
    *this=next;
    return state();
  }
  void reset() {*this=MotionGatedFreeIntegral(clear_on_error_crossing_);}
  Step state() const {return {integral_,event_time_,sign_,events_,sign_!=0};}

 private:
  void advance(double time,double qa,double error,double weight,int direction) {
    if (!seen_) {
      seen_=true; direction_=direction; time_=reference_time_=time;
      qa_=reference_=qa; error_=error; weight_=weight;
      return;
    }
    if (time==time_) return;
    const double dt=time-time_, delta=qa-reference_;
    if (!std::isfinite(delta)) throw std::invalid_argument("A displacement overflow");
    // Integrate only an already observed permission. A displacement first seen
    // at this timestamp cannot retroactively enable the preceding interval.
    const bool old_permission=sign_!=0 && time<event_time_+hold;
    if (old_permission && weight==0. &&
        (!clear_on_error_crossing_ || (error*sign_>0. && error_*sign_>0.))) {
      const double proposed=integral_+direction*gain*dt*.5*(error_+error);
      if (!std::isfinite(proposed)) throw std::invalid_argument("Integral overflow");
      integral_=std::clamp(proposed,-limit,limit);
      if (!clear_on_error_crossing_) {
        // Fixed causal contrast: retain the active friction-support memory
        // across zero error and unwind by the same Ki, without reversing force.
        // A permission expiry/reversal and contact still clear immediately.
        const int sign_b=direction*sign_;
        integral_=sign_b*std::clamp(sign_b*integral_,0.,limit);
      }
    } else integral_=0.;
    if (!old_permission) {sign_=0; event_time_=-1.;}

    if (weight>0.) {
      // Entering even the blending region revokes memory and motion history.
      // Leaving contact must observe new A motion before compensation resumes.
      integral_=0.; sign_=0; event_time_=-1.; reference_=qa; reference_time_=time;
    } else if (time-reference_time_>hold+1e-12) {
      reference_=qa; reference_time_=time;
    } else if (std::abs(delta)>=progress) {
      const int new_sign=delta>0. ? 1 : -1;
      if (new_sign!=sign_) integral_=0.;
      sign_=new_sign; event_time_=time; ++events_;
      reference_=qa; reference_time_=time;
    }
    // Both policies prohibit force against the observed master direction. The
    // default resets on error reversal; the contrast unwinds continuously.
    if (sign_==0 || (clear_on_error_crossing_ && error*sign_<=0.)) integral_=0.;
    time_=time; qa_=qa; error_=error; weight_=weight;
  }
  bool seen_{};
  bool clear_on_error_crossing_{true};
  int direction_{1},sign_{};
  double time_{},qa_{},error_{},weight_{},reference_{},reference_time_{};
  double event_time_{-1.},integral_{};
  std::uint64_t events_{};
};
} // namespace surface_research
