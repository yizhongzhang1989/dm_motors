#pragma once

#include <cmath>
#include <optional>
#include <stdexcept>

namespace surface_research
{
// Offline candidate only. Tustin realization of z(s)/v_relative(s)=1/(1+.008s).
// For coupling D, host forces are +D*z and -direction*D*z. Native local B
// remains local; the native common-velocity cancellation is removed.
// The continuous filter's passivity is not a claim about delayed, quantized
// hardware. Full native torque, motion and release checks remain necessary.
class RelativeDampingFilter
{
public:
  static constexpr double tau = .008;

  double update(double relative_velocity, double now)
  {
    if (!std::isfinite(relative_velocity) || !std::isfinite(now) || now < 0.) {
      throw std::invalid_argument("Nonfinite relative damping observation/time");
    }
    if (time_) {
      const double dt = now - *time_;
      if (dt < 0. || dt > .02 + 1e-12) {
        throw std::invalid_argument("Stale or regressed relative damping clock");
      }
      if (dt == 0.) {return state_;}
      const double a = dt / (2. * tau);
      state_ = ((1. - a) * state_ + a * (relative_velocity + previous_)) / (1. + a);
    }
    previous_ = relative_velocity;
    time_ = now;
    if (!std::isfinite(state_)) {throw std::runtime_error("Nonfinite relative damping state");}
    return state_;
  }

  void reset() {time_.reset(); state_ = previous_ = 0.;}
  double state() const {return state_;}

private:
  std::optional<double> time_;
  double state_{0.};
  double previous_{0.};
};
}  // namespace surface_research
