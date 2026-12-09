#pragma once
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace surface_research {

struct DualRateSpringInput {
  std::int64_t now_ns{}, compact_common_ns{}, native_common_ns{};
  double compact_error{}, native_error{}, contact_weight{};
};

struct DualRateSpringStep {
  double shaped_error{}, slow_state{};
  bool slow_advanced{}, inactive_reset{}, first_zero{};
};

// Offline primitive only. Both errors must already have independently bound
// origins and causal, source-checked common-time pairs. Native error is RID80
// motor position, never RID81. This class does not establish those contracts.
// Slow state advances on native acquisition time only; the fast branch uses
// compact position. The ideal constant-input gain remains one, without a
// deadzone, when both inputs represent the same displacement.
class DualRateSpring {
 public:
  DualRateSpring(double high_ratio,double tau) : ratio_(high_ratio),tau_(tau) {
    if(!std::isfinite(ratio_) || ratio_<=0. || ratio_>1. ||
       !std::isfinite(tau_) || tau_<=0. || tau_>1.5)
      throw std::invalid_argument("Invalid dual-rate spring coefficients");
  }

  DualRateSpringStep update(const DualRateSpringInput& in) {
    constexpr std::int64_t maximum_age=20'000'000;
    if(in.now_ns<0 || in.compact_common_ns<0 || in.native_common_ns<0 ||
       in.compact_common_ns>in.now_ns || in.native_common_ns>in.now_ns ||
       in.now_ns-in.compact_common_ns>maximum_age || in.now_ns-in.native_common_ns>maximum_age ||
       !std::isfinite(in.compact_error) || !std::isfinite(in.native_error) ||
       !std::isfinite(in.contact_weight) || in.contact_weight<0. || in.contact_weight>1.)
      throw std::invalid_argument("Invalid or stale dual-rate spring input");
    if(seen_) {
      if(in.now_ns<last_.now_ns || in.compact_common_ns<last_.compact_common_ns ||
         in.native_common_ns<last_.native_common_ns ||
         in.compact_common_ns-last_.compact_common_ns>maximum_age ||
         in.native_common_ns-last_.native_common_ns>maximum_age)
        throw std::invalid_argument("Dual-rate spring acquisition clock changed or stalled");
      if(in.compact_common_ns==last_.compact_common_ns &&
         (in.compact_error!=last_.compact_error || in.contact_weight!=last_.contact_weight))
        throw std::invalid_argument("Compact pair changed at identical acquisition time");
      if(in.native_common_ns==last_.native_common_ns && in.native_error!=last_.native_error)
        throw std::invalid_argument("Native pair changed at identical acquisition time");
    }
    double next=slow_,previous=previous_input_;
    DualRateSpringStep step;
    step.first_zero=!seen_;
    step.inactive_reset=in.contact_weight==0.;
    step.slow_advanced=seen_ && in.native_common_ns>last_.native_common_ns;
    if(!seen_ || step.inactive_reset) {
      next=previous=0.;
    } else if(step.slow_advanced) {
      const double dt=(in.native_common_ns-last_.native_common_ns)*1e-9;
      const double a=dt/(2*tau_);
      next=((1-a)*slow_+a*(in.native_error+previous_input_))/(1+a);
      previous=in.native_error;
    }
    step.slow_state=next;
    step.shaped_error=step.first_zero || step.inactive_reset ? 0. :
      ratio_*in.compact_error+(1-ratio_)*next;
    if(!std::isfinite(step.shaped_error) || !std::isfinite(next))
      throw std::invalid_argument("Nonfinite dual-rate spring proposal");
    // Nothing above changes stored state; failed observations are atomic.
    last_=in;slow_=next;previous_input_=previous;seen_=true;
    return step;
  }

  void reset() {seen_=false;last_={};slow_=previous_input_=0.;}
  double slow_state() const {return slow_;}
  double previous_input() const {return previous_input_;}
  bool seen() const {return seen_;}
  DualRateSpringInput last() const {return last_;}

 private:
  double ratio_,tau_;
  bool seen_{false};
  DualRateSpringInput last_{};
  double slow_{},previous_input_{};
};
} // namespace surface_research
