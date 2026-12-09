#pragma once
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace surface_research {
// Trailing master-position secant. Every interpolation point is already
// received at the caller's common acquisition time. No source-clock input.
class PositionIncrementVelocityReference32 {
 public:
  static constexpr double window = .032;
  static constexpr std::size_t capacity = 128;
  double update(double position, double time) {
    if (!std::isfinite(position) || !std::isfinite(time) || time < 0.)
      throw std::invalid_argument("Finite position reference and clock required");
    if (count_ && time == time_) {
      if (position != position_)
        throw std::invalid_argument("Changed position at unchanged reference clock");
      return value_;
    }
    if (count_ && (!(time > time_) || time-time_ > .020+1e-12))
      throw std::invalid_argument("Position reference clock must advance within20ms");
    std::size_t head = head_, count = count_;
    const double boundary = time-window;
    while (count > 1 && samples_[(head+1)%capacity].time <= boundary) {
      head = (head+1)%capacity;
      --count;
    }
    if (count >= capacity)
      throw std::invalid_argument("Position reference history capacity exceeded");
    double next = 0.;
    if (count) {
      const auto left = samples_[head];
      double start = left.time, start_position = left.position;
      if (left.time < boundary) {
        const auto right = count > 1 ? samples_[(head+1)%capacity] : Sample{time,position};
        const double fraction = (boundary-left.time)/(right.time-left.time);
        if (!(fraction >= 0. && fraction <= 1.))
          throw std::runtime_error("Missing past position bracket");
        start = boundary;
        start_position += fraction*(right.position-left.position);
      }
      next = (position-start_position)/(time-start);
      if (!std::isfinite(next))
        throw std::runtime_error("Nonfinite position increment reference");
    }
    // Commit only after the whole proposal is finite and valid. The enclosing
    // KnownFreeFollower copy adds complete-pair encoding/budget validation.
    samples_[(head+count)%capacity] = {time,position};
    head_ = head; count_ = count+1;
    time_ = time; position_ = position; value_ = next;
    return value_;
  }
  double value() const { return value_; }
  void reset() { head_ = count_ = 0; time_ = position_ = value_ = 0.; }
 private:
  struct Sample { double time{}, position{}; };
  std::array<Sample,capacity> samples_{};
  std::size_t head_{}, count_{};
  double time_{}, position_{}, value_{};
};
} // namespace surface_research
