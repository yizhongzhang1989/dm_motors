#pragma once
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

namespace dm_motor {
// No lease/target/enable state. One finite observation interval cannot be renewed.
class DisabledPositionObservationSession {
public:
  static constexpr double maximum_duration = 2.1;
  bool configured() const { return !source_.empty(); }
  bool active(double now) const {
    return configured() && std::isfinite(now) && now >= started_ && now < until_;
  }
  void arm(std::string source, double now, double duration) {
    if (source.empty() || source.size() > 128 || !std::isfinite(now) || now < 0 ||
        !std::isfinite(duration) || duration < .05 || duration > maximum_duration ||
        !std::isfinite(now + duration) || now + duration <= now) {
      throw std::invalid_argument("disabled observation requires source and finite .05..2.1s interval");
    }
    if (configured()) {throw std::runtime_error("disabled observation already armed; no renewal");}
    source_ = std::move(source); started_ = now; until_ = now + duration; ++generation_;
  }
  void clear() { source_.clear(); started_ = until_ = 0; }
  const std::string & source() const { return source_; }
  uint64_t generation() const { return generation_; }
  double deadline() const { return until_; }
private:
  std::string source_;
  double started_{0}, until_{0};
  uint64_t generation_{0};
};
}  // namespace dm_motor
