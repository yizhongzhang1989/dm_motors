#pragma once
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Model-only negative own-velocity low-pass paired with native D reduced by .2.
// Native D=.8 plus -.2*LP30ms(v) preserves the original ideal DC resistance.
// High-frequency native feedback is reduced; delivery/native/reporting lags
// remain independent. This is not a delayed-system passivity guarantee.
// Time is accepted feedback-receive time, not hidden device acquisition time.
class OwnLowpassDampingReference {
 public:
  static constexpr double extra_d = -.2, tau = .030, max_gap = .020;
  void reset() { *this = OwnLowpassDampingReference(); }
  double filtered_velocity() const { return filtered_; }
  double update(double time, double centered_velocity) {
    if (!std::isfinite(time) || time < 0 || !std::isfinite(centered_velocity) ||
        std::abs(centered_velocity) > 50.)
      throw std::invalid_argument("Lowpass reference requires finite bounded delivered input");
    if (!initialized_) {
      initialized_ = true; time_ = time; input_ = centered_velocity;
      return 0.;
    }
    const double dt = time - time_;
    if (dt < 0 || dt > max_gap + 1e-12 || (dt == 0 && centered_velocity != input_))
      throw std::invalid_argument("Lowpass reference has discontinuous feedback-receive time");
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
