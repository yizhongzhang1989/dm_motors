#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <string>

namespace can_bus {
// One broker-owned recovery. Times are monotonic host nanoseconds. A send-return
// receipt starts each hold; only later native status can confirm device disable.
// No reset/re-enable API exists. Explicit hard STOP always preempts this sequence.
class FiniteNativeRecovery {
 public:
  enum class Phase {Idle, Armed, Braking, CStop, AHold, AStop, Observe, Done, HardStop};
  enum Action : unsigned {None=0, ABrake=1, CBrake=2, StopC=4, StopA=8, Poll=16, StopAll=32};
  struct Sample {uint64_t acquired{}; double position{}, velocity{}, torque{}; unsigned status{};};
  static constexpr uint64_t period=2000000, freshness=4000000;
  static constexpr uint64_t brake_duration=300000000, a_hold_duration=5000000000;
  static constexpr uint64_t observation_duration=2100000000, maximum_activity=6000000000;
  static constexpr uint64_t send_deadline=8000000, recovery_feedback_timeout=100000000;

  bool observe(unsigned axis, const Sample & sample, uint64_t now) {
    if (axis<1 || axis>3) return false;
    auto & old=samples_[axis-1];
    if (!sample.acquired || sample.acquired>now || (old.acquired && sample.acquired<=old.acquired) ||
        !std::isfinite(sample.position) || !std::isfinite(sample.velocity) || !std::isfinite(sample.torque)) {
      if (phase_!=Phase::Idle && !terminal()) hard_stop("invalid native feedback");
      return false;
    }
    old=sample;
    if (phase_!=Phase::Idle && !terminal()) {
      if ((axis==2 && sample.status!=0) || (axis!=2 && sample.status>1)) {
        hard_stop("unexpected native status");
      } else if (sample.status==0 && ((axis==1 && !a_stop_at_) || (axis==3 && !c_stop_at_))) {
        hard_stop("axis disabled before planned stop");
      } else if (axis!=2 && (std::abs(sample.position-origins_[axis==1?0:1])>.015 ||
                 std::abs(sample.velocity)>.1 || std::abs(sample.torque)>.8)) {
        hard_stop("native motion limit");
      }
    }
    return true;
  }

  bool arm(uint64_t now) {
    if (phase_!=Phase::Idle || !now) return false;
    for (unsigned i=0;i<3;++i) {
      const auto & s=samples_[i];
      if (!fresh(s,now,i==1?20000000:freshness) || s.status!=(i==1?0u:1u) ||
          (i!=1 && (std::abs(s.velocity)>.1 || std::abs(s.torque)>.8))) return false;
    }
    origins_={samples_[0].position,samples_[2].position};
    phase_=Phase::Armed; armed_at_=last_now_=now;
    return true;
  }

  bool request(uint64_t now, const std::string & reason) {
    if (phase_!=Phase::Armed || !clock(now)) return false;
    phase_=Phase::Braking; requested_at_=now; next_output_=now; reason_=reason;
    return true;
  }

  // Only the broker's local successful-send boundary may supply this witness.
  // A different C command or a gap cannot count towards a continuous brake.
  void normal_c_completed(bool exact_brake, uint64_t now) {
    if (phase_!=Phase::Armed || !clock(now)) return;
    if (!exact_brake) {normal_begin_=normal_last_=0; return;}
    if (!normal_last_ || now-normal_last_>=freshness) normal_begin_=now;
    normal_last_=now;
  }

  bool normal_finish(uint64_t now) {
    if (phase_!=Phase::Armed || !clock(now) || now-armed_at_>=maximum_activity ||
        !normal_begin_ || !normal_last_ || now-normal_last_>=freshness ||
        normal_last_-normal_begin_<brake_duration) return false;
    for (unsigned i=0;i<3;++i)
      if (!fresh(samples_[i],now,i==1?20000000:freshness) || samples_[i].status!=(i==1?0u:1u)) return false;
    // Reuse the witnessed brake, with no second 300ms phase or ordinary output.
    c_brake_at_=normal_begin_;requested_at_=next_output_=now;phase_=Phase::CStop;
    reason_="normal release handed off after witnessed C brake";
    return true;
  }

  unsigned actions(uint64_t now) {
    if (phase_==Phase::Idle || phase_==Phase::Done) return None;
    if (!clock(now) || phase_==Phase::HardStop) return StopAll;
    if (pending_ && now-pending_at_>=send_deadline) {
      hard_stop("recovery send not completed within8ms"); return StopAll;
    }
    if (phase_==Phase::Armed) {
      bool stale=false;
      for (unsigned i=0;i<3;++i) stale |= !fresh(samples_[i],now,i==1?20000000:freshness);
      if (samples_[0].status!=1 || samples_[2].status!=1) {
        hard_stop("axis disabled before recovery"); return StopAll;
      }
      if (stale || now-armed_at_>=maximum_activity)
        request(now,stale?"native feedback freshness expired":"finite activity duration expired");
      else return None;
    }
    if (pending_) return None;
    for (const auto & s:samples_) {
      if (!fresh(s,now,recovery_feedback_timeout)) {
        hard_stop("native feedback missing during recovery"); return StopAll;
      }
    }
    if (phase_==Phase::Braking && c_brake_at_ && now-c_brake_at_>=brake_duration) {
      phase_=Phase::CStop; next_output_=now;
    }
    if (phase_==Phase::AHold && now-c_stop_at_>=a_hold_duration) {
      phase_=Phase::AStop; next_output_=now;
    }
    if (phase_==Phase::Observe) {
      const bool all_disabled=disabled_after(0,a_stop_at_,now) && disabled_after(1,a_stop_at_,now) &&
                              disabled_after(2,c_stop_at_,now);
      if (all_disabled) {if(!disabled_since_) disabled_since_=now;}
      else disabled_since_=0;
      if (disabled_since_ && now-disabled_since_>=observation_duration) {
        phase_=Phase::Done; return None;
      }
      if ((!disabled_since_ && now-a_stop_at_>=20000000) ||
          now-a_stop_at_>=observation_duration+20000000) {
        hard_stop("continuous disabled observation not established"); return StopAll;
      }
    }
    if (now<next_output_) return None;
    next_output_=now+period; // no catch-up bursts and no extension of hold deadlines
    unsigned result=Poll;
    if (phase_==Phase::Braking) result|=ABrake|CBrake;
    if (phase_==Phase::CStop) result|=ABrake|StopC;
    if (phase_==Phase::AHold) result|=ABrake;
    if (phase_==Phase::AStop) result|=StopA|StopC;
    pending_=result; pending_at_=now;
    return result;
  }

  bool completed(unsigned action, uint64_t now) {
    if (!action || (action&(action-1)) || !(pending_&action) || !clock(now) ||
        now-pending_at_>=send_deadline || terminal()) {
      hard_stop("invalid recovery completion"); return false;
    }
    if (action==CBrake && !c_brake_at_) c_brake_at_=now;
    if (action==StopC && phase_==Phase::CStop) {c_stop_at_=now; phase_=Phase::AHold;}
    if (action==StopA && phase_==Phase::AStop) {a_stop_at_=now; phase_=Phase::Observe;}
    pending_ &= ~action;
    return true;
  }

  void hard_stop(const std::string & reason) {
    if (phase_!=Phase::HardStop) reason_=reason;
    phase_=Phase::HardStop; pending_=None;
  }
  Phase phase() const {return phase_;}
  bool terminal() const {return phase_==Phase::Done || phase_==Phase::HardStop;}
  bool recovering() const {return phase_!=Phase::Idle && phase_!=Phase::Armed && !terminal();}
  const std::string & reason() const {return reason_;}
  uint64_t requested_at() const {return requested_at_;}
  uint64_t c_brake_at() const {return c_brake_at_;}
  uint64_t c_stop_at() const {return c_stop_at_;}
  uint64_t a_stop_at() const {return a_stop_at_;}
 private:
  Phase phase_{Phase::Idle};
  std::array<Sample,3> samples_{};
  std::array<double,2> origins_{};
  uint64_t armed_at_{},last_now_{},requested_at_{},c_brake_at_{},c_stop_at_{},a_stop_at_{};
  uint64_t next_output_{},pending_at_{},disabled_since_{};
  uint64_t normal_begin_{},normal_last_{};
  unsigned pending_{};
  std::string reason_;
  bool clock(uint64_t now) {
    if (!now || now<last_now_) {hard_stop("monotonic clock regressed"); return false;}
    last_now_=now; return true;
  }
  static bool fresh(const Sample & s,uint64_t now,uint64_t limit) {
    return s.acquired && s.acquired<=now && now-s.acquired<limit;
  }
  bool disabled_after(unsigned index,uint64_t stopped,uint64_t now) const {
    const auto & s=samples_[index];
    return s.acquired>stopped && s.status==0 && fresh(s,now,20000000);
  }
};
} // namespace can_bus
