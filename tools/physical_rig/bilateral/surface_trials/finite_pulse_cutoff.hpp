#pragma once
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace surface_research {
// One execution-side pulse episode. The caller must pre-stage the low target,
// service deadline() locally, validate feedback, and send/confirm that target.
// Closing admission does NOT change a motor's already-held command. This is
// not a hardware timer, transport implementation, or real-time guarantee.
class FinitePulseCutoff {
 public:
  explicit FinitePulseCutoff(int64_t width) : width_(width) {
    if (width <= 0) throw std::invalid_argument("Positive finite pulse width required");
  }
  bool admit_high(int64_t now) {
    observe(now);
    if (closed_) return false;
    if (start_ < 0) {
      if (now > std::numeric_limits<int64_t>::max() - width_)
        throw std::overflow_error("Pulse deadline overflow");
      start_ = now; deadline_ = now + width_;
    }
    return now < deadline_;
  }
  bool low_due(int64_t now) {
    observe(now);
    return start_ >= 0 && !closed_ && now >= deadline_;
  }
  void low_sent(int64_t now) { observe(now); closed_ = true; }
  void stop(int64_t now) { observe(now); closed_ = true; }
  int64_t start() const { return start_; }
  int64_t deadline() const { return deadline_; }
  bool closed() const { return closed_; }
 private:
  void observe(int64_t now) {
    if (now < 0 || now < last_) throw std::invalid_argument("Monotonic pulse clock required");
    last_ = now;
  }
  const int64_t width_;
  int64_t last_{-1}, start_{-1}, deadline_{-1};
  bool closed_{false};
};
}
