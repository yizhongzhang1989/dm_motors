#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace surface_research {
// Causal 24 ms mean velocity from reported compact positions. The sample at
// t-window is interpolated only within already received history. Before enough
// history exists, the initial position extends backwards as constant.
// This changes the peer reference only; it is not a new safety-speed estimate.
class PositionWindowVelocity24 {
 public:
  static constexpr double window=.024, max_gap=.020;
  void reset() {*this=PositionWindowVelocity24();}
  double value() const {return value_;}
  double update(double position,double time) {
    if(!std::isfinite(position)||!std::isfinite(time)||time<0)
      throw std::invalid_argument("Position velocity requires finite observations");
    if(history_.empty()) {
      history_.push_back({time,position});return 0.;
    }
    const auto last=history_.back();
    const double dt=time-last.time;
    if(!std::isfinite(dt)||dt<0||dt>max_gap+1e-12||
       (dt==0&&position!=last.position)||!std::isfinite(position-last.position))
      throw std::invalid_argument("Position velocity chronology or displacement invalid");
    if(dt==0)return value_;
    auto next=history_;
    next.push_back({time,position});
    const double boundary=time-window;
    while(next.size()>1&&next[1].time<=boundary)next.pop_front();
    if(next.size()>512)throw std::invalid_argument("Position velocity history overflow");
    double past=next.front().position;
    if(next.front().time<boundary) {
      if(next.size()<2)throw std::logic_error("Position velocity bracket unavailable");
      const auto a=next[0],b=next[1];
      past+=(b.position-a.position)*((boundary-a.time)/(b.time-a.time));
    }
    const double velocity=(position-past)/window;
    if(!std::isfinite(past)||!std::isfinite(velocity))
      throw std::invalid_argument("Position velocity arithmetic overflow");
    history_.swap(next);value_=velocity;return value_;
  }
 private:
  struct Observation {double time,position;};
  std::deque<Observation> history_;
  double value_{0};
};
}  // namespace surface_research
