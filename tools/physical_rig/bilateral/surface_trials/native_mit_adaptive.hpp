#pragma once
// Timestamped asynchronous feedback candidate. No hardware admission.
#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace native_mit_adaptive {
constexpr double bin = 25. / 65535.;
struct Sample {double time, aq, cq, av, cv;};
enum Phase {Settle, Pulse, Track, Withdraw, Recover, Stop, Failed};
struct Decision {double force; Phase phase; int damping_code;};

class Policy {
 public:
  explicit Policy(double start) : start_(start) {}
  void observe_axis(bool axis_a, double acquired, double position, double centered_velocity) {
    auto & h=axis_a?a_history_:c_history_;
    if(!std::isfinite(acquired)||!std::isfinite(position)||!std::isfinite(centered_velocity)||
      (!h.empty()&&(acquired<=h.back().time||acquired-h.back().time>.004+1e-9)))
      throw std::invalid_argument("Native feedback chronology or acquisition gap");
    if(h.empty()) {if(axis_a)a0_=position;else c0_=position;}
    h.push_back({acquired,position,centered_velocity});
    while(h.size()>1&&h[1].time<acquired-.15)h.pop_front();
  }
  void observe(Sample s) {
    observe_axis(true,s.time,s.aq,s.av);observe_axis(false,s.time,s.cq,s.cv);
  }
  Decision at(int tick,double now) {
    if(tick!=next_ || !std::isfinite(now) || now<start_ ||
       now-(start_+tick*.002) < -.001 || now-(start_+tick*.002) > .004 ||
       (last_decision_>=0 && (now<=last_decision_||now-last_decision_>.004)) ||
       a_history_.empty()||c_history_.empty())
      throw std::invalid_argument("Finite500Hz decision deadline/history required");
    for(const auto *h:{&a_history_,&c_history_})
      if(now-h->back().time < 0 || now-h->back().time>.004)
        throw std::invalid_argument("Native feedback must be acquired within4ms");
    ++next_;last_decision_=now;
    const double age=now-start_;
    const auto &a=a_history_.back();const auto &c=c_history_.back();
    const Sample s{std::min(a.time,c.time),a.q,c.q,a.v,c.v};
    if (age>=6 && phase_!=Stop) phase_=Failed;
    if (phase_==Failed || phase_==Stop) return {0,phase_,native_damping_code(now)};
    if (phase_==Settle && tick>=25) phase_=Pulse;
    if (phase_==Pulse) {
      const int k=tick-25;
      amplitude_=std::min(.65,.02+.01*(k/5));
      // A brief breakaway attempt followed by four reduced-force source periods.
      // The cycle mean is preserved on transfer to avoid a needless torque gap.
      force_=(k%5==0)?amplitude_:.3*amplitude_;
      // Never replace the next full breakaway pulse with its cycle mean.
      // Acknowledged C motion may arrive at any phase of the source cycle.
      // Preserve its peak and first reduced interval before handing off.
      if (c0_-s.cq>=bin && k%5>=2) {
        phase_=Track; force_=.44*amplitude_;integral_=force_;tracking_at_=now;
      } else if (age>=1.2) phase_=Failed;
    }
    if (phase_==Track) {
      // Slow integral loading follows measured C speed; native D remains low.
      // No position spring or unbounded integral is hidden in this candidate.
      if(coupled_at_<0 && s.aq-a0_>=bin) {
        coupled_at_=now;a_ff_start_=std::max({0.,estimated_velocity(true),s.av});
        c_speed_start_=std::max(0.,-estimated_c_velocity());
        integral_=force_-a_ff_start_; // Preserve force at the split.
      }
      const double blend=coupled_at_<0?0.:std::clamp((now-coupled_at_)/.04,0.,1.);
      const double a_ff=coupled_at_<0?0.:a_ff_start_+blend*(.045-a_ff_start_);
      // Fade native damping only after acquired A motion. Compensate the
      // changing D term along the captured-to-reference velocity transition.
      // This is a bounded scheduled feedforward, not a fast velocity loop.
      const double c_speed=coupled_at_<0?0.:c_speed_start_+blend*(.045-c_speed_start_);
      const double c_correction=491*5/4095.*c_speed_start_
          -native_damping_code(now)*5/4095.*c_speed;
      integral_+=2.*(.045+estimated_c_velocity())*.002;
      force_=std::clamp(integral_+a_ff-c_correction,0.,.65);
      integral_=force_-a_ff+c_correction; // Bounded-output anti-windup.
      if (now-tracking_at_>.10 && coupled_at_>=0 && now-coupled_at_>=.04
          && native_damping_code(now)==164 && moving(now)) {
        phase_=Withdraw;withdraw_at_=now;withdraw_tick_=tick;withdraw_force_=force_;moving_witness_=true;
      }
    }
    if (phase_==Withdraw) {
      // Three validated control decisions terminate the finite native ramp.
      // Wall-clock jitter must not leave an extra force code at its last point.
      force_=withdraw_force_*std::max(0.,1-(tick-withdraw_tick_)/3.);
      if (tick-withdraw_tick_>=3) phase_=Recover;
    }
    if (phase_==Recover) {
      force_=0;
      if (now-withdraw_at_>=.308) phase_=Stop;
    }
    if (phase_==Settle || phase_==Failed || phase_==Stop) force_=0;
    return {force_,phase_,native_damping_code(now)};
  }
  bool moving(double now) const {
    for(bool axis_a:{true,false}) {
      const auto &h=axis_a?a_history_:c_history_;
      if(h.empty()||now-h.back().time<0||now-h.back().time>.004)return false;
      for(double window:{.02,.1}) {
        const auto &last=h.back();const double begin=last.time-window;
        auto first=std::lower_bound(h.begin(),h.end(),begin-1e-9,
          [](const AxisSample&s,double t){return s.time<t;});
        // Use an acquired point at/after the window start, never an older point
        // that could inflate movement. Permit up to4ms edge sampling variation.
        if(first==h.end()||first->time-begin>.004||
          std::distance(first,h.end())<(window==.02?5:31))return false;
        const double progress=axis_a?last.q-first->q:first->q-last.q;
        if(progress<(window==.02?2*bin:5*bin)-1e-12)return false;
      }
    }
    return true;
  }
  bool witnessed() const {return moving_witness_;}
  int native_damping_code(double now) const {
    if(coupled_at_<0)return 491;
    const double blend=std::clamp((now-coupled_at_)/.04,0.,1.);
    return int(std::lround(491+(164-491)*blend));
  }
  static int baseline_ff(int damping_code) {
    if(damping_code<164 || damping_code>491)throw std::invalid_argument("C damping outside declared transition");
    return int(std::lround(2047.5+2.5*damping_code*5/4095.));
  }
  double estimated_c_velocity() const {
    return estimated_velocity(false);
  }
  double estimated_velocity(bool axis_a) const {
    const auto &h=axis_a?a_history_:c_history_;
    if(h.empty())throw std::invalid_argument("Native position history missing");
    const auto &last=h.back();const double begin=last.time-.04;
    auto first=std::lower_bound(h.begin(),h.end(),begin-1e-9,
      [](const AxisSample&s,double t){return s.time<t;});
    // Include one genuine acquired point before the edge when necessary;
    // regression uses its real timestamp, without resampling or extrapolation.
    if(first!=h.begin() && (first==h.end()||first->time>begin+1e-9))--first;
    if(first==h.end()||last.time-first->time<.04-1e-9)
      throw std::invalid_argument("Position slope needs40ms acquired span");
    double sx=0,sy=0,sxx=0,sxy=0;int n=0;
    for(auto it=first;it!=h.end();++it) {
      const double x=it->time-last.time,y=it->q-last.q;
      sx+=x;sy+=y;sxx+=x*x;sxy+=x*y;++n;
    }
    if(n<20)throw std::invalid_argument("Position slope lacks native samples");
    const double denominator=sxx-sx*sx/n;
    if(!(denominator>0))throw std::invalid_argument("Position slope lacks time span");
    return (sxy-sx*sy/n)/denominator;
  }
  double withdrawal_time() const {return withdraw_at_;}
  Phase phase() const {return phase_;}
 private:
  double start_,a0_{0},c0_{0},force_{0},amplitude_{0},tracking_at_{0},withdraw_at_{-1},withdraw_force_{0};
  double integral_{0},coupled_at_{-1},a_ff_start_{0},c_speed_start_{0};
  int next_{0},withdraw_tick_{-1}; Phase phase_{Settle}; bool moving_witness_{false};
  struct AxisSample {double time,q,v;};
  std::deque<AxisSample> a_history_,c_history_;
  double last_decision_{-1};
};
}  // namespace native_mit_adaptive
