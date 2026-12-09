#pragma once
// Finite low-speed diagnostic. Completion does not certify moving release.
#include "native_mit_adaptive.hpp"
#include <array>

namespace native_mit_identification {
using native_mit_adaptive::Decision;
using native_mit_adaptive::Phase;
constexpr unsigned task_kind = 10;
constexpr double duration = .9;

class Policy {
 public:
  explicit Policy(double start) : start_(start) {
    if (!std::isfinite(start)) throw std::invalid_argument("Identification start time");
  }
  void observe_axis(bool axis_a, double acquired, double position, double velocity) {
    auto &s = axes_[axis_a ? 0 : 1];
    if (!std::isfinite(acquired) || !std::isfinite(position) || !std::isfinite(velocity) ||
        (s.seen && (acquired <= s.time || acquired - s.time > .004 + 1e-9)))
      throw std::invalid_argument("Identification native chronology/gap");
    if (!s.seen) s.origin = position;
    s.seen = true; s.time = acquired; s.position = position; s.velocity = velocity;
    // A diagnostic stop request is latched even if a later sample is quiet.
    if (std::abs(position - s.origin) >= 4 * native_mit_adaptive::bin ||
        std::abs(velocity) >= 200. / 4095. - 1e-12) stop_requested_ = true;
  }
  Decision at(int tick, double now) {
    if (tick != next_ || !std::isfinite(now) || now < start_ ||
        now - (start_ + tick * .002) < -.001 ||
        now - (start_ + tick * .002) > .004 ||
        (next_ && (now <= last_ || now - last_ > .004)))
      throw std::invalid_argument("Identification finite500Hz decision deadline");
    for (const auto &s : axes_)
      if (!s.seen || now < s.time || now - s.time > .004)
        throw std::invalid_argument("Identification needs both fresh native axes");
    ++next_; last_ = now;
    if (phase_ == native_mit_adaptive::Stop || phase_ == native_mit_adaptive::Failed)
      return {0, phase_, 164};
    if (now - start_ >= duration) {
      phase_ = native_mit_adaptive::Failed; return {0, phase_, 164};
    }
    if (release_ < 0 && (stop_requested_ || tick >= 195)) release_ = now;
    if (release_ >= 0) {
      const double age = now - release_;
      phase_ = age >= .348 ? native_mit_adaptive::Stop : native_mit_adaptive::Recover;
      // Retain initial damping for40ms after removing force. Then provide
      // over300ms of the broker's exact164/2048 neutral before handoff.
      return {0, phase_, age < .04 ? 491 : 164};
    }
    if (tick < 25) { phase_ = native_mit_adaptive::Settle; return {0, phase_, 491}; }
    phase_ = native_mit_adaptive::Pulse;
    const int k = tick - 25;
    const double amplitude = .02 + .01 * (k / 5);
    return {(k % 5 == 0 ? 1. : .3) * amplitude, phase_, 491};
  }
  Phase phase() const { return phase_; }
  double release_time() const { return release_; }
  static int baseline_ff(int kd) { return native_mit_adaptive::Policy::baseline_ff(kd); }
 private:
  struct Axis { bool seen{}; double time{}, position{}, velocity{}, origin{}; };
  std::array<Axis, 2> axes_{};
  double start_, last_{}, release_{-1};
  int next_{};
  bool stop_requested_{};
  Phase phase_{native_mit_adaptive::Settle};
};
}
