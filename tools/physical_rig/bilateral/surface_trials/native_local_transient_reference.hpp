#pragma once
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Model-only positive low-pass reference paired with an extra native D=0.1.
// The ideal added effort is 0.1*(LP(v)-v), tau=30ms. The real native velocity
// path, reported velocity path, codec and delivery delays remain independent.
// This continuous-time identity is not a delayed-system passivity guarantee.
class NativeLocalTransientReference {
 public:
  static constexpr double extra_d = .1, tau = .030, max_gap = .020;
  void reset() { *this = NativeLocalTransientReference(); }
  double filtered_velocity() const { return filtered_; }
  double update(double time, double centered_velocity) {
    if (!std::isfinite(time) || time < 0 || !std::isfinite(centered_velocity) ||
        std::abs(centered_velocity) > 50.)
      throw std::invalid_argument("Transient reference requires finite bounded delivered input");
    if (!initialized_) {
      initialized_ = true; time_ = time; input_ = centered_velocity;
      return 0.;
    }
    const double dt = time - time_;
    if (dt < 0 || dt > max_gap + 1e-12 || (dt == 0 && centered_velocity != input_))
      throw std::invalid_argument("Transient reference has discontinuous acquisition time");
    if (dt == 0) return extra_d * filtered_;
    const double next = filtered_ + (centered_velocity - filtered_) * (-std::expm1(-dt/tau));
    if (!std::isfinite(next)) throw std::invalid_argument("Nonfinite transient reference state");
    filtered_ = next; input_ = centered_velocity; time_ = time;
    return extra_d * filtered_;
  }
 private:
  bool initialized_{false};
  double time_{0}, input_{0}, filtered_{0};
};
}  // namespace surface_research
