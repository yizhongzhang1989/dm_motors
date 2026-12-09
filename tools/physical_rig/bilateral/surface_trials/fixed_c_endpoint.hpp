#pragma once
#include <cstdint>
#include <limits>
#include <string>

// Software-only candidate. The caller must authenticate the registered C route,
// current source, native mode and independent supervision before register_once.
// This object neither sends a motor command nor proves device execution.
namespace surface_research {
class FixedCEndpoint {
 public:
  static constexpr uint64_t duration_ns = 26000000000ULL;
  static constexpr uint64_t write_limit_ns = 4000000ULL;
  static constexpr uint64_t registration_age_ns = 20000000ULL;
  static constexpr uint64_t minimum_lead_ns = 20000000ULL;
  static constexpr uint64_t maximum_lead_ns = 200000000ULL;
  enum class Phase : unsigned {Idle, Armed, WritePending, ZeroWritten, Cancelled, Fault};
  enum class Action : unsigned {None, WriteZero, HardStop};
  struct Registration {
    uint64_t epoch{}, sequence{}, sent_ns{}, start_ns{}, endpoint_ns{};
    std::string token, source, plan_sha256;
    bool operator==(const Registration & r) const {
      return epoch==r.epoch && sequence==r.sequence && sent_ns==r.sent_ns &&
        start_ns==r.start_ns && endpoint_ns==r.endpoint_ns && token==r.token &&
        source==r.source && plan_sha256==r.plan_sha256;
    }
  };

  bool register_once(const Registration & r, uint64_t expected_epoch,
                     const std::string & expected_plan, uint64_t now,
                     bool authenticated_route_and_source) {
    if (phase_ != Phase::Idle) {
      if (phase_==Phase::Armed && authenticated_route_and_source && r.epoch==expected_epoch &&
          r.plan_sha256==expected_plan && r==registration_ && now>=last_now_ && now<r.start_ns) {
        last_now_=now; return true;
      }
      return false;
    }
    if (!authenticated_route_and_source || !expected_epoch || r.epoch!=expected_epoch ||
        !r.sequence || !r.sent_ns || r.sent_ns>now || now-r.sent_ns>=registration_age_ns ||
        r.start_ns<now || r.start_ns-now<minimum_lead_ns || r.start_ns-now>maximum_lead_ns ||
        r.start_ns>std::numeric_limits<uint64_t>::max()-duration_ns-write_limit_ns ||
        r.endpoint_ns!=r.start_ns+duration_ns || !identifier(r.token) || !identifier(r.source) ||
        r.plan_sha256.size()!=64 || r.plan_sha256.find_first_not_of("0123456789abcdef")!=std::string::npos ||
        r.plan_sha256!=expected_plan) return false;
    registration_=r; phase_=Phase::Armed; last_now_=now;
    return true;
  }

  Action poll(uint64_t now) {
    if (phase_==Phase::Idle || phase_==Phase::Cancelled) return Action::None;
    if (!clock(now) || phase_==Phase::Fault) return Action::HardStop;
    if (phase_==Phase::ZeroWritten) return Action::None;
    if (now>registration_.endpoint_ns+write_limit_ns)
      return fail("fixed C zero host-write deadline missed");
    if (phase_==Phase::WritePending || now<registration_.endpoint_ns) return Action::None;
    phase_=Phase::WritePending;
    return Action::WriteZero;
  }

  // Called only with the actual successful host-send completion of our exact
  // internally generated zero. Selecting/enqueuing a frame cannot call this.
  bool zero_written(uint64_t completed_ns) {
    if (phase_!=Phase::WritePending || !clock(completed_ns) ||
        completed_ns<registration_.endpoint_ns ||
        completed_ns>registration_.endpoint_ns+write_limit_ns) {
      fail("invalid or late fixed C zero completion"); return false;
    }
    zero_written_ns_=completed_ns; phase_=Phase::ZeroWritten; return true;
  }

  // Any preceding STOP/FD, source/identity fault or supervision loss cancels the
  // future zero. A cancelled epoch has no rearm/reset operation.
  void cancel(const std::string & reason) {
    if (phase_==Phase::Fault) return;
    phase_=Phase::Cancelled; if (reason_.empty()) reason_=reason;
  }
  Phase phase() const {return phase_;}
  const Registration & registration() const {return registration_;}
  uint64_t zero_written_ns() const {return zero_written_ns_;}
  const std::string & reason() const {return reason_;}
 private:
  static bool identifier(const std::string & s) {
    return !s.empty() && s.size()<=128 &&
      s.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-/.")==std::string::npos;
  }
  bool clock(uint64_t now) {
    if (!now || now<last_now_) {fail("endpoint monotonic clock regressed"); return false;}
    last_now_=now; return true;
  }
  Action fail(const std::string & reason) {
    phase_=Phase::Fault; if (reason_.empty()) reason_=reason; return Action::HardStop;
  }
  Phase phase_{Phase::Idle};
  Registration registration_{};
  uint64_t last_now_{}, zero_written_ns_{};
  std::string reason_;
};
}  // namespace surface_research
