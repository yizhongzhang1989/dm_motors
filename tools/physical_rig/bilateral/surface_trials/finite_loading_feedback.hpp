#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Offline loading-source candidate. It changes the artificial C input, not
// the bilateral controller. The preceding observed error acts over each dt.
// A finite caller must reset on withdrawal/STOP and keep all native limits.
class FiniteLoadingFeedback {
 public:
  static constexpr double bin = 25. / 65535.;
  static constexpr double gain = 1.5, rate_limit = .010;
  static constexpr int limit_codes = 40;
  static constexpr double age_limit = .020, duration_limit = 26.;
  struct Output {double correction, error, preceding_rate; int codes;};
  void reset() {*this = FiniteLoadingFeedback();}
  Output update(double time, double sample_time, double position,
                double origin, double reference_delta) {
    if (!std::isfinite(time) || !std::isfinite(sample_time) ||
        !std::isfinite(position) || !std::isfinite(origin) ||
        !std::isfinite(reference_delta) || time < 0 || sample_time < 0 ||
        sample_time > time || time-sample_time > age_limit+1e-12)
      throw std::invalid_argument("Finite loading feedback requires fresh causal observations");
    if (initialized_ && (time < time_ || time-time_ > age_limit+1e-12 ||
        time-start_ >= duration_limit || sample_time < sample_time_ || origin != origin_ ||
        (sample_time == sample_time_ && position != position_) ||
        (time == time_ && (sample_time != sample_time_ || reference_delta != reference_))))
      throw std::invalid_argument("Finite loading feedback chronology or binding changed");
    const double error = position-origin-reference_delta;
    if (!std::isfinite(error)) throw std::invalid_argument("Nonfinite loading error");
    if (initialized_ && time == time_) return output_;
    auto next = *this;
    double rate = 0.;
    if (initialized_) {
      const double excess = std::copysign(std::max(0.,std::abs(output_.error)-bin),output_.error);
      rate = std::clamp(gain*excess,-rate_limit,rate_limit);
      next.integral_ = std::clamp(integral_+rate*(time-time_),-limit_codes*bin,limit_codes*bin);
    } else {next.start_ = time; next.origin_ = origin; next.initialized_ = true;}
    next.time_ = time; next.sample_time_ = sample_time;
    next.position_ = position; next.reference_ = reference_delta;
    next.output_ = {next.integral_,error,rate,static_cast<int>(std::lround(next.integral_/bin))};
    if (!std::isfinite(next.integral_) || std::abs(next.output_.codes) > limit_codes)
      throw std::invalid_argument("Invalid loading correction");
    *this = next; return output_;
  }
 private:
  bool initialized_{false};
  double start_{0}, time_{0}, sample_time_{0}, position_{0}, origin_{0}, reference_{0}, integral_{0};
  Output output_{};
};
} // namespace surface_research
