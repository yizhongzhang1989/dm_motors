#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace surface_research {
// Offline prototype. The ledger covers the desired and encoded FF field held
// between ACTUAL transmissions. It is not physical torque/work or passivity.
// propose() must not change state; commit() is called only after a successful
// send. Unsent/skipped proposals incur no error. A withdrawal discards debt and
// never emits repayment after STOP. Only the two adjacent FF codes are allowed.
class TxResidualQuantizer {
 public:
  static constexpr double step=20./4095., horizon=.002, maximum_hold=.020;
  struct Proposal {
    double time{}, requested{}, decoded{}, residual_before{}, hold_duration{};
    int code{};
    uint64_t generation{};
  };
  static double decode(int code) {return -10.+code*20./4095.;}

  Proposal propose(double time,double requested) const {
    if (!std::isfinite(time) || time<0 || !std::isfinite(requested) ||
        requested < -10. || requested > 10.)
      throw std::invalid_argument("Invalid transmit time or FF request");
    const double held=active_ ? time-time_ : 0.;
    if (active_ && (held<=0 || held>maximum_hold+1e-12))
      throw std::invalid_argument("Non-increasing or expired transmit clock");
    const double residual=residual_+(active_ ? (requested_-decoded_)*held : 0.);
    if (!std::isfinite(residual) || std::abs(residual)>step*(maximum_hold+horizon)+1e-12)
      throw std::invalid_argument("Transmit residual bound exceeded");
    const int lower=std::clamp(int((requested+10.)/20.*4095.),0,4095);
    const int upper=std::min(4095,lower+1);
    const double lo=decode(lower),hi=decode(upper);
    const double elo=residual+(requested-lo)*horizon;
    const double ehi=residual+(requested-hi)*horizon;
    const int chosen=std::abs(elo)<=std::abs(ehi) ? lower : upper;
    const double decoded=decode(chosen);
    if (std::abs(requested-decoded)>step+1e-12)
      throw std::invalid_argument("Nonadjacent transmit correction");
    return {time,requested,decoded,residual,held,chosen,generation_};
  }

  void commit(const Proposal& p) {
    const auto expected=propose(p.time,p.requested);
    if (p.generation!=generation_ || p.code!=expected.code ||
        p.decoded!=expected.decoded || p.residual_before!=expected.residual_before ||
        p.hold_duration!=expected.hold_duration)
      throw std::invalid_argument("Stale or modified transmit proposal");
    time_=p.time;requested_=p.requested;decoded_=p.decoded;
    residual_=p.residual_before;active_=true;++generation_;
  }

  // Called at the actual outgoing withdrawal/FD boundary, not the last control
  // computation. The caller may record this residual, but must not repay it.
  double withdraw(double time) {
    if (!std::isfinite(time) || time<0 || (active_ && time<time_))
      throw std::invalid_argument("Invalid withdrawal time");
    const double final=residual_+(active_ ? (requested_-decoded_)*(time-time_) : 0.);
    active_=false;time_=requested_=decoded_=residual_=0.;++generation_;
    return final;
  }
  bool active() const {return active_;}
  double residual() const {return residual_;}
  uint64_t generation() const {return generation_;}
 private:
  bool active_{};
  double time_{},requested_{},decoded_{},residual_{};
  uint64_t generation_{};
};
} // namespace surface_research
