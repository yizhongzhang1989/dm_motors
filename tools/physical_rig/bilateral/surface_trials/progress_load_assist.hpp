#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace surface_research
{
// Research only. A 120 ms common-time position history must resolve net travel
// on BOTH axes, in the same direction. Latest filtered velocities must agree.
// This does not remove static breakaway effort or establish passivity.
class ProgressLoadAssist
{
public:
  static constexpr double position_bin = 25. / 65535.;
  static constexpr double history_seconds = .12;

  double update(double time, const std::array<double, 2> & position,
    double va, double vb, double spring, double gain)
  {
    if (!std::isfinite(time) || !std::isfinite(position[0]) ||
      !std::isfinite(position[1]) || !std::isfinite(va) || !std::isfinite(vb) ||
      !std::isfinite(spring) || !std::isfinite(gain) || gain < 0. || gain > 1.5)
    {throw std::invalid_argument("Invalid progress assistance input");}
    if (!history_.empty()) {
      const auto & last = history_.back();
      if (time < last.time || time-last.time > .02+1e-12)
      {throw std::invalid_argument("Discontinuous progress assistance clock");}
      if (time == last.time && position != last.position)
      {throw std::invalid_argument("Changed position at duplicate acquisition time");}
    }
    if (history_.empty() || time > history_.back().time) {
      history_.push_back({time, position});
      const double past = time-history_seconds;
      while (history_.size() > 2 && history_[1].time <= past) {history_.pop_front();}
      if (history_.size() > 4096)
      {throw std::invalid_argument("Unbounded progress assistance history");}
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
    if (gain == 0. || direction_*va <= 0. || direction_*vb <= 0.) {return 0.;}
    const double velocity_weight = std::tanh(std::min(std::abs(va), std::abs(vb))/.005);
    return direction_*.06*std::tanh(gain*std::abs(spring)/.06)*weight_*velocity_weight;
  }

  void reset() {history_.clear(); weight_ = 0.; direction_ = 0.;}

private:
  struct Point {double time; std::array<double, 2> position;};
  std::deque<Point> history_;
  double weight_{0.}, direction_{0.};
};
}  // namespace surface_research
