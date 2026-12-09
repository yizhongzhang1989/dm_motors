#pragma once
#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace can_bus
{
// Broker-local lease. Both peers use the broker epoch and this host's steady
// clock; heartbeat acceptance cannot reset the finite activity deadline.
class FiniteSupervision
{
  struct Peer {uint64_t sequence{0}, sent{0};};
  std::array<Peer, 2> peers_{};
  uint64_t epoch_, timeout_, duration_, started_{0};
  bool active_{false}, latched_{false};
  std::string reason_;

  bool fresh(const Peer & p, uint64_t now) const
  {
    return p.sequence && p.sent && p.sent <= now && now - p.sent < timeout_;
  }
public:
  FiniteSupervision(uint64_t epoch, int64_t timeout_ms, int64_t duration_ms)
  : epoch_(epoch), timeout_(0), duration_(0)
  {
    if (timeout_ms == 0) {return;}
    if (timeout_ms < 5 || timeout_ms > 100 || duration_ms < 100 || duration_ms > 60000) {
      throw std::invalid_argument("Supervision timeout must be 5..100 ms; duration 100..60000 ms");
    }
    timeout_ = uint64_t(timeout_ms) * 1000000;
    duration_ = uint64_t(duration_ms) * 1000000;
  }
  bool enabled() const {return timeout_ != 0;}
  bool active() const {return active_;}
  uint64_t started() const {return started_;}
  const std::string & reason() const {return reason_;}

  bool expired(uint64_t now)
  {
    if (latched_) {return true;}
    if (!enabled() || !active_) {return false;}
    if (now < started_ || now - started_ >= duration_) {
      reason_ = "finite supervision duration expired";
    } else if (!fresh(peers_[0], now)) {
      reason_ = "control owner heartbeat expired";
    } else if (!fresh(peers_[1], now)) {
      reason_ = "independent monitor heartbeat expired";
    } else {return false;}
    latched_ = true;
    return true;
  }
  bool heartbeat(size_t peer, uint64_t epoch, uint64_t sequence, uint64_t sent, uint64_t now)
  {
    // Check old leases before accepting a late heartbeat: reception cannot heal
    // an already expired active session, even if the IO timer has not run yet.
    if (!enabled() || expired(now) || peer >= peers_.size() || epoch != epoch_ ||
      !sequence || !sent || sent > now || now - sent >= timeout_ ||
      sequence <= peers_[peer].sequence || sent <= peers_[peer].sent) {return false;}
    peers_[peer] = {sequence, sent};
    return true;
  }
  bool latched() const {return latched_;}
  uint64_t peer_sequence(size_t peer) const {return peers_.at(peer).sequence;}
  uint64_t peer_sent(size_t peer) const {return peers_.at(peer).sent;}
  bool ready_now(uint64_t now) const
  {
    return !enabled() || (!latched_ && fresh(peers_[0], now) && fresh(peers_[1], now) &&
      (!active_ || (now >= started_ && now - started_ < duration_)));
  }
  bool ready(uint64_t now)
  {
    return !expired(now) && ready_now(now);
  }
  void activate(uint64_t now)
  {
    if (!enabled()) {return;}
    if (!ready(now)) {throw std::runtime_error("Both supervision heartbeats required before motion");}
    if (!active_) {started_ = now; active_ = true;}
  }
};
}
