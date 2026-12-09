#pragma once
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Dedicated free B leader reference. Local MIT damping and other peer
// references remain independent. Caller commits this state with a valid pair.
class FreeLeaderVelocityReference32 {
 public:
  static constexpr double time_constant = .032;
  double update(double velocity, double acquisition_time) {
    if (!std::isfinite(velocity) || !std::isfinite(acquisition_time) ||
        acquisition_time < 0. || (seen_ && acquisition_time < time_))
      throw std::invalid_argument("Finite nondecreasing free-leader reference clock required");
    if (!seen_) {
      time_ = acquisition_time;
      seen_ = true;
      return value_;
    }
    const double dt = acquisition_time-time_;
    if (dt == 0.) return value_;
    const double alpha = -std::expm1(-dt/time_constant);
    const double next = (1.-alpha)*value_+alpha*velocity;
    if (!std::isfinite(next))
      throw std::runtime_error("Nonfinite free-leader reference output");
    time_ = acquisition_time;
    value_ = next;
    return value_;
  }
  double value() const { return value_; }
  void reset() { seen_ = false; time_ = value_ = 0.; }
 private:
  bool seen_{};
  double time_{}, value_{};
};
} // namespace surface_research
