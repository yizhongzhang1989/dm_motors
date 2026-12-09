#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace surface_research
{
// Model-only candidate. Both axes must show same-direction net progress over
// 120 ms. Smooth the load before limiting assistance; do not gate on an
// instantaneous quantized velocity. The signed filtered master spring force
// must oppose resolved travel; assisting spring load is never rectified into
// extra drive. This is not a passivity guarantee.
class ResistingLoadAssist
{
public:
  static constexpr double position_bin = 25. / 65535.;
  static constexpr double history_seconds = .12;
  static constexpr double load_time_constant = .05;
  static constexpr double torque_cap = .03;

  double update(double time, const std::array<double, 2> & position,
    double spring, double gain)
  {
    if (!std::isfinite(time) || time < 0. || !std::isfinite(position[0]) ||
      !std::isfinite(position[1]) || !std::isfinite(spring) ||
      !std::isfinite(gain) || gain < 0. || gain > 1.5)
    {throw std::invalid_argument("Invalid history assistance input");}
    if (!history_.empty()) {
      const auto & last = history_.back();
      if (time < last.time || time-last.time > .02+1e-12)
      {throw std::invalid_argument("Discontinuous history assistance clock");}
      if (time == last.time && position != last.position)
      {throw std::invalid_argument("Changed position at duplicate acquisition time");}
    }
    if (history_.empty() || time > history_.back().time) {
      if (!history_.empty()) {
        const double alpha = -std::expm1(-(time-history_.back().time)/load_time_constant);
        load_ += alpha*(spring-load_);
      }
      history_.push_back({time, position});
      const double past = time-history_seconds;
      while (history_.size() > 2 && history_[1].time <= past) {history_.pop_front();}
      if (history_.size() > 4096)
      {throw std::invalid_argument("Unbounded history assistance history");}
      weight_ = 0.; direction_ = 0.;
      if (history_.size() >= 2 && history_.front().time <= past) {
        const auto & a = history_[0];
        const auto & b = history_[1];
        const double fraction = (past-a.time)/(b.time-a.time);
        std::array<double, 2> delta{};
        for (size_t i = 0; i < 2; ++i) {
          delta[i] = position[i]-(a.position[i]+fraction*(b.position[i]-a.position[i]));
          if (!std::isfinite(delta[i]))
          {throw std::invalid_argument("Nonfinite resolved displacement");}
        }
        if ((delta[0] > 0. && delta[1] > 0.) || (delta[0] < 0. && delta[1] < 0.)) {
          const double progress = std::min(std::abs(delta[0]), std::abs(delta[1]));
          const double x = std::clamp((progress/position_bin-2.)/4., 0., 1.);
          weight_ = x*x*(3.-2.*x);
          direction_ = std::copysign(1., delta[0]);
        }
      }
    }
    if (gain == 0.) {return 0.;}
    return direction_*torque_cap*std::tanh(gain*std::max(0.,-direction_*load_)/torque_cap)*weight_;
  }

  void reset() {history_.clear(); load_ = 0.; weight_ = 0.; direction_ = 0.;}

private:
  struct Point {double time; std::array<double, 2> position;};
  std::deque<Point> history_;
  double load_{0.}, weight_{0.}, direction_{0.};
};
}  // namespace surface_research
