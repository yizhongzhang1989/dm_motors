#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace surface_research
{
// Model-only B-axis dither. A resolved master displacement enables a bounded
// carrier; no direction or load rectification. Only a constant envelope has
// zero mean over a carrier period. This is not a passivity guarantee.
class MotionDither
{
public:
  static constexpr double position_bin = 25. / 65535.;
  static constexpr double history_seconds = .12;
  static constexpr double ramp_seconds = .05;
  static constexpr double frequency_hz = 40.;
  static constexpr double torque_cap = .18;

  double update(double time, double master_position)
  {
    if (!std::isfinite(time) || time < 0. || !std::isfinite(master_position))
    {throw std::invalid_argument("Invalid motion dither input");}
    if (!history_.empty()) {
      const auto & last = history_.back();
      if (time < last.time || time-last.time > .02+1e-12)
      {throw std::invalid_argument("Discontinuous motion dither clock");}
      if (time == last.time) {
        if (master_position != last.position)
        {throw std::invalid_argument("Changed position at duplicate acquisition time");}
        return output_;
      }
    }
    const double dt = history_.empty() ? 0. : time-history_.back().time;
    if (history_.empty()) {origin_time_ = time;}
    history_.push_back({time, master_position});
    const double past = time-history_seconds;
    while (history_.size() > 2 && history_[1].time <= past) {history_.pop_front();}
    if (history_.size() > 4096)
    {throw std::invalid_argument("Unbounded motion dither history");}
    double wanted = 0.;
    if (history_.size() >= 2 && history_.front().time <= past) {
      const auto & a = history_[0];
      const auto & b = history_[1];
      const double fraction = (past-a.time)/(b.time-a.time);
      const double delta = master_position-(a.position+fraction*(b.position-a.position));
      if (!std::isfinite(delta))
      {throw std::invalid_argument("Nonfinite resolved displacement");}
      const double x = std::clamp((std::abs(delta)/position_bin-2.)/4., 0., 1.);
      wanted = x*x*(3.-2.*x);
    }
    envelope_ += std::clamp(wanted-envelope_, -dt/ramp_seconds, dt/ramp_seconds);
    const double cycles = std::remainder((time-origin_time_)*frequency_hz, 1.);
    output_ = torque_cap*envelope_*std::sin(6.2831853071795864769*cycles);
    return output_;
  }

  void reset() {history_.clear(); envelope_ = 0.; output_ = 0.; origin_time_ = 0.;}

private:
  struct Point {double time; double position;};
  std::deque<Point> history_;
  double envelope_{0.}, output_{0.}, origin_time_{0.};
};
}  // namespace surface_research
