#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace surface_research {
// Experimental bias, using only accepted common-time observations. This class
// provides no force calibration, plant prediction or hardware admission.
class MotionConditionedErrorBias {
 public:
  static constexpr double bin = 25. / 65535.;
  static constexpr double deadzone = 2. * bin, window = .100;
  static constexpr double gain = 100., cap = .2, contact_decay = .1;
  struct Step {
    double memory{}, displacement{}, error{};
    int motion_direction{};
    bool motion_proven{}, integrating{};
  };

  Step update(double time, double position_a, double error,
              double weight, int direction) {
    auto pending = *this;
    pending.advance(time, position_a, error, weight, direction);
    *this = std::move(pending);
    return step_;
  }
  // Observation history advances even when the complete command budget rejects
  // an increment. Call only on a private proposal before committing the pair.
  void freeze_integration(double previous_memory) {
    if (!std::isfinite(previous_memory) || std::abs(previous_memory) > cap)
      throw std::invalid_argument("Invalid previous bias");
    if (step_.integrating) {
      step_.memory = previous_memory;
      step_.integrating = false;
    }
  }
  void reset() { *this = MotionConditionedErrorBias{}; }
  const Step & step() const { return step_; }

 private:
  struct Point { double time, position; };
  std::deque<Point> history_;
  Step step_{};
  double last_time_{}, last_position_{}, last_error_{}, last_weight_{};
  int last_direction_{1};
  bool seen_{};

  void advance(double time, double position, double error,
               double weight, int direction) {
    if (!std::isfinite(time) || time < 0 || !std::isfinite(position) ||
        !std::isfinite(error) || !std::isfinite(weight) || weight < 0 ||
        weight > 1 || (direction != 1 && direction != -1))
      throw std::invalid_argument("Invalid bias observation");
    const double dt = seen_ ? time - last_time_ : 0.;
    if (seen_ && (dt < 0 || dt > .020 + 1e-12))
      throw std::invalid_argument("Discontinuous bias clock");
    if (seen_ && dt == 0.) {
      if (position != last_position_ || error != last_error_ ||
          weight != last_weight_ || direction != last_direction_)
        throw std::invalid_argument("Changed bias observation at duplicate time");
      return;
    }
    const Step previous = step_;
    history_.push_back({time, position});
    const double cutoff = time - window;
    while (history_.size() > 1 && history_[1].time <= cutoff)
      history_.pop_front();
    step_ = {};
    step_.memory = previous.memory;
    step_.error = error;
    if (history_.size() >= 2 && history_.front().time <= cutoff) {
      const auto &left = history_[0];
      const auto &right = history_[1];
      const double at_cutoff = left.position + (right.position-left.position) *
          ((cutoff-left.time)/(right.time-left.time));
      step_.displacement = position - at_cutoff;
      // Native-code equality can differ by a few floating-point ulps.
      // Use the existing native position checker's numerical tolerance.
      step_.motion_proven = std::abs(step_.displacement) + 1e-12 >= deadzone;
      if (step_.motion_proven)
        step_.motion_direction = step_.displacement > 0 ? 1 : -1;
    }
    const bool reversed = previous.motion_direction != 0 &&
        step_.motion_direction != 0 &&
        previous.motion_direction != step_.motion_direction;
    if (weight == 1. || reversed ||
        direction != last_direction_ ||
        step_.motion_direction * error < -deadzone ||
        (step_.motion_proven && step_.memory * direction * step_.motion_direction < 0.)) {
      step_.memory = 0.;
    } else if (!step_.motion_proven || weight > 0.) {
      step_.memory *= std::exp(-dt / contact_decay);
    } else if (previous.motion_proven &&
               previous.motion_direction == step_.motion_direction) {
      // Do not backdate a newly observed motion permit. Within the deadzone,
      // retain the learned bias; crossing zero alone does not remove it.
      const double excess = std::max(0., std::abs(error) - deadzone);
      if (excess > 0.) {
        const double increment = direction * std::copysign(excess, error) * gain * dt;
        const double next = std::clamp(step_.memory + increment, -cap, cap);
        step_.integrating = next != step_.memory;
        step_.memory = next;
      }
    }
    if (!std::isfinite(step_.memory))
      throw std::runtime_error("Nonfinite bias state");
    seen_ = true;
    last_time_ = time; last_position_ = position; last_error_ = error;
    last_weight_ = weight; last_direction_ = direction;
  }
};
}  // namespace surface_research
