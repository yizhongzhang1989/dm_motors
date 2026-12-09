#pragma once
// Offline candidate only. This has no transport or hardware admission.
#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace mit_breakaway {
constexpr double bin = 25. / 65535.;
struct Sample {double time, aq, cq, av, cv;};
enum Phase {Settle, Pulse, Track, Withdraw, Recover, Stop, Failed};
struct Decision {double force; Phase phase; int damping_code;};

class Policy {
 public:
  explicit Policy(double start) : start_(start) {}
  void observe(Sample s) {
    if (!std::isfinite(s.time) || !std::isfinite(s.aq) || !std::isfinite(s.cq) ||
        !std::isfinite(s.av) || !std::isfinite(s.cv) || (!samples_.empty() && s.time<=samples_.back().time))
      throw std::invalid_argument("Feedback chronology/finite values");
    if (samples_.empty()) {a0_=s.aq;c0_=s.cq;}
    samples_.push_back(s);
    while(samples_.size()>1 && samples_[1].time<s.time-.15) samples_.pop_front();
  }
  Decision at(int tick,double now) {
    if (tick!=next_++ || std::abs(now-(start_+tick*.002))>1e-8 || samples_.empty() ||
        now-samples_.back().time<0 || now-samples_.back().time>.02)
      throw std::invalid_argument("Finite500Hz decision/fresh feedback required");
    const double age=now-start_;
    const auto s=samples_.back();
    if (age>=6 && phase_!=Stop) phase_=Failed;
    if (phase_==Failed || phase_==Stop) return {0,phase_,native_damping_code(now)};
    if (phase_==Settle && age>=.05) phase_=Pulse;
    if (phase_==Pulse) {
      const int k=tick-25;
      amplitude_=std::min(.65,.02+.01*(k/5));
      // A brief breakaway attempt followed by four reduced-force source periods.
      // The cycle mean is preserved on transfer to avoid a needless torque gap.
      force_=(k%5==0)?amplitude_:.3*amplitude_;
      if (c0_-s.cq>=bin) {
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
      const double a_ff=coupled_at_<0?0.:a_ff_start_+blend*(.04-a_ff_start_);
      // Fade native damping only after acquired A motion. Compensate the
      // changing D term along the captured-to-reference velocity transition.
      // This is a bounded scheduled feedforward, not a fast velocity loop.
      const double c_speed=coupled_at_<0?0.:c_speed_start_+blend*(.04-c_speed_start_);
      const double c_correction=491*5/4095.*c_speed_start_
          -native_damping_code(now)*5/4095.*c_speed;
      integral_+=2.*(.04+estimated_c_velocity())*.002;
      force_=std::clamp(integral_+a_ff-c_correction,0.,.65);
      integral_=force_-a_ff+c_correction; // Bounded-output anti-windup.
      if (now-tracking_at_>.10 && coupled_at_>=0 && now-coupled_at_>=.04
          && native_damping_code(now)==164 && moving(now)) {
        phase_=Withdraw;withdraw_at_=now;withdraw_force_=force_;moving_witness_=true;
      }
    }
    if (phase_==Withdraw) {
      force_=withdraw_force_*std::max(0.,1-(now-withdraw_at_)/.008);
      if (now-withdraw_at_>=.008) phase_=Recover;
    }
    if (phase_==Recover) {
      force_=0;
      if (now-withdraw_at_>=.308) phase_=Stop;
    }
    if (phase_==Settle || phase_==Failed || phase_==Stop) force_=0;
    return {force_,phase_,native_damping_code(now)};
  }
  bool moving(double now) const {
    const auto last=samples_.back();
    if (now-last.time>.004 || samples_.size()<51) return false;
    for (double window : {.02,.1}) {
      const double begin=last.time-window;
      auto it=std::lower_bound(samples_.begin(),samples_.end(),begin-1e-9,
        [](const Sample&s,double t){return s.time<t;});
      if(it==samples_.end() || it->time-begin>1e-6) return false;
      const double need=window==.02?2*bin:5*bin;
      if(last.aq-it->aq<need-1e-12 || it->cq-last.cq<need-1e-12) return false;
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
    const auto last=samples_.back();
    double sx=0,sy=0,sxx=0,sxy=0;int n=0;
    for(const auto&s:samples_)if(s.time>=last.time-.04-1e-9) {
      const double x=s.time-last.time,y=axis_a?s.aq-last.aq:s.cq-last.cq;
      sx+=x;sy+=y;sxx+=x*x;sxy+=x*y;++n;
    }
    if(n<21)throw std::invalid_argument("Position slope needs21 acquired samples in40ms");
    const double denominator=sxx-sx*sx/n;
    if(!(denominator>0))throw std::invalid_argument("Position slope lacks time span");
    return (sxy-sx*sy/n)/denominator;
  }
  double withdrawal_time() const {return withdraw_at_;}
  Phase phase() const {return phase_;}
 private:
  double start_,a0_{0},c0_{0},force_{0},amplitude_{0},tracking_at_{0},withdraw_at_{-1},withdraw_force_{0};
  double integral_{0},coupled_at_{-1},a_ff_start_{0},c_speed_start_{0};
  int next_{0}; Phase phase_{Settle}; bool moving_witness_{false};
  std::deque<Sample> samples_;
};
}  // namespace mit_breakaway
