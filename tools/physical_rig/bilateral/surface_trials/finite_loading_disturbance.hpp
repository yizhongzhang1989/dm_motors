#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Finite artificial C loading source, not bilateral friction compensation.
// Opposite A/C encoders give U = uC-uA and p = JC*vC-JA*vA: the
// equal-sign internal coupling torques cancel. All inputs are received
// positions and full *sent-command* estimates, never plant/applied truth.
// Q(s)=1/(1+T*s): estimate = Q^2 U - (JC*qC-JA*qA)'' filtered by Q^2.
// Native sensing/actuator delays and the fixed inertia remain hypotheses.
class FiniteLoadingDisturbance {
 public:
  static constexpr double inertia_a=.00321590732034782;
  static constexpr double inertia_c=.0029449522510387725;
  static constexpr double tau=.100, cap=.400, max_age=.020, duration=26.;
  struct Output {double raw{}, bounded{}, acceleration_a{}, acceleration_c{}, filtered_drive{};};
  void reset() {*this=FiniteLoadingDisturbance();}
  Output update(double time,double sample_a,double sample_c,double qa,double qc,
                double torque_a,double torque_c) {
    for(double value:{time,sample_a,sample_c,qa,qc,torque_a,torque_c})
      if(!std::isfinite(value))throw std::invalid_argument("Nonfinite loading observer input");
    if(time<0 || sample_a<0 || sample_c<0 || sample_a>time || sample_c>time ||
       time-sample_a>max_age+1e-12 || time-sample_c>max_age+1e-12 ||
       std::abs(torque_a)>.8 || std::abs(torque_c)>.8)
      throw std::invalid_argument("Loading observer age or full sent torque bound");
    if(seen_ && (time<time_ || time-time_>max_age+1e-12 || time-start_>=duration ||
       sample_a<sample_a_ || sample_c<sample_c_ ||
       (sample_a==sample_a_ && qa!=qa_) || (sample_c==sample_c_ && qc!=qc_) ||
       (time==time_ && (sample_a!=sample_a_ || sample_c!=sample_c_ ||
                       torque_a!=ta_ || torque_c!=tc_))))
      throw std::invalid_argument("Loading observer chronology or sample identity changed");
    if(seen_ && time==time_)return output_;
    auto next=*this;
    if(!seen_) {
      next.seen_=true;next.start_=time;next.origin_a_=qa;next.origin_c_=qc;
    } else {
      const double h=(time-time_)/tau;
      next.a_.advance(qa_-origin_a_,h);
      next.c_.advance(qc_-origin_c_,h);
      next.u_.advance(tc_-ta_,h);
    }
    const double aa=((qa-next.origin_a_)-2*next.a_.first+next.a_.second)/(tau*tau);
    const double ac=((qc-next.origin_c_)-2*next.c_.first+next.c_.second)/(tau*tau);
    const double raw=next.u_.second-inertia_c*ac+inertia_a*aa;
    for(double value:{aa,ac,raw})
      if(!std::isfinite(value))throw std::invalid_argument("Loading observer state overflow");
    next.output_={raw,std::clamp(raw,-cap,cap),aa,ac,next.u_.second};
    next.time_=time;next.sample_a_=sample_a;next.sample_c_=sample_c;
    next.qa_=qa;next.qc_=qc;next.ta_=torque_a;next.tc_=torque_c;
    *this=next;return output_;
  }
 private:
  struct Cascade {
    double first{},second{};
    void advance(double preceding_input,double h) {
      // Exact ZOH propagation of two identical poles. The newly received
      // value cannot act retroactively on the preceding interval.
      const double decay=std::exp(-h);
      second=preceding_input+((second-preceding_input)+(first-preceding_input)*h)*decay;
      first=preceding_input+(first-preceding_input)*decay;
    }
  };
  Cascade a_,c_,u_;
  bool seen_{};
  double time_{},start_{},sample_a_{},sample_c_{},origin_a_{},origin_c_{};
  double qa_{},qc_{},ta_{},tc_{};
  Output output_{};
};
} // namespace surface_research
