#pragma once

// Finite diagnostic only. This policy neither enables nor disables a device.
// A caller must enforce freshness, full effort, independent STOP and FD tail.
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <optional>
#include "onset_output_motion.hpp"
#include "onset_compact_motion.hpp"

namespace c_onset_probe {
constexpr double position_bin = 25. / 65535.;
constexpr double velocity_bin = 100. / 4095.;
constexpr double step = .002;
constexpr int prefix_ticks = 100, ramp_ticks = 1440, brake_ticks = 252;
constexpr int maximum_ticks = prefix_ticks + ramp_ticks + brake_ticks;
constexpr int damping_code = 327;

enum Reason { None, PositionOnset, VelocityOnset, OppositeMotion, NoOnset, TravelReserve, OutputMotionOnset };
enum Phase { Settle, Ramp, Brake, Done };
enum Profile { Legacy327, Historical491128 };
// The opposed A witness is an offline candidate until separately admitted.
// C still supplies the ramp; the coupled A shaft rotates in the opposite sense.
enum Witness { CAxisOnset, OpposedAAxisOnset, OpposedAOutputMotion, OpposedAJointMotion };
struct Target {
  Phase phase; int torque_code; int damping_code; Reason reason;
  int velocity_code{2047};
  int a_velocity_code{2047}, a_damping_code{819}, a_torque_code{2050};
};

class Policy {
 public:
  Policy(double start, double origin, int direction, Profile profile = Legacy327,
         Witness witness = CAxisOnset)
      : start_(start), origin_(origin), direction_(direction),
        observed_direction_(witness != CAxisOnset ? -direction : direction),
        profile_(profile), witness_(witness) {
    if (!std::isfinite(start) || !std::isfinite(origin) || std::abs(direction) != 1)
      throw std::invalid_argument("finite origin/start and signed direction required");
    if (profile != Legacy327 && profile != Historical491128)
      throw std::invalid_argument("only the two fixed diagnostic profiles exist");
    if ((witness != CAxisOnset && witness != OpposedAAxisOnset && witness != OpposedAOutputMotion && witness != OpposedAJointMotion) ||
        (witness != CAxisOnset && profile != Historical491128))
      throw std::invalid_argument("opposed A witness requires the fixed damped pair");
    if (witness == OpposedAOutputMotion || witness == OpposedAJointMotion) output_.emplace(start, -direction);
    if (witness == OpposedAJointMotion) compact_.emplace(start, -direction);
  }

  // Only newly acquired feedback can qualify a continuous observation window.
  // Repeated polling of one packet must never manufacture sustained motion.
  void observe(double receive, uint64_t sequence, double position, double velocity) {
    if (compact_) { compact_->observe(receive, sequence, position, velocity); return; }
    if (witness_ == OpposedAOutputMotion)
      throw std::invalid_argument("output witness accepts only native position observations");
    if (!std::isfinite(receive) || !std::isfinite(position) || !std::isfinite(velocity))
      throw std::invalid_argument("nonfinite feedback");
    if (have_sample_ && sequence == last_sequence_) {
      if (receive != last_receive_ || position != last_position_ || velocity != last_velocity_)
        throw std::invalid_argument("same feedback sequence changed payload");
      return;
    }
    if (have_sample_ && (sequence < last_sequence_ || receive <= last_receive_))
      throw std::invalid_argument("feedback chronology");
    if (have_sample_ && receive - last_receive_ >= .020) {
      position_samples_ = velocity_samples_ = 0;
      crossing_ = 0.;
    }
    have_sample_ = true;
    last_sequence_ = sequence; last_receive_ = receive;
    last_position_ = position; last_velocity_ = velocity;
    if (brake_tick_ >= 0 || receive < start_ + prefix_ticks * step) return;
    const double progress = observed_direction_ * (position - origin_);
    const double centered = observed_direction_ * (velocity + 50. / 4095.);
    if (progress <= -4 * position_bin) pending_ = OppositeMotion;
    if (progress >= 4 * position_bin - 1e-12) {
      if (position_samples_++ == 0) crossing_ = receive;
      if (position_samples_ >= 3 && receive - crossing_ >= .020 - 1e-12 && pending_ == None)
        pending_ = PositionOnset;
    } else { position_samples_ = 0; crossing_ = 0.; }
    if (centered >= 4 * velocity_bin - 1e-12) {
      if (++velocity_samples_ >= 2 && pending_ == None) pending_ = VelocityOnset;
    } else velocity_samples_ = 0;
  }

  void observe_output(double receive, uint64_t sequence, double position) {
    if (!output_) throw std::invalid_argument("native output witness not selected");
    output_->observe(receive, sequence, position);
    have_sample_ = true; last_receive_ = receive;
    if (brake_tick_ >= 0) return;
    const auto& evidence = output_->evidence();
    if (pending_ == OutputMotionOnset && !evidence.sustained) pending_ = None;
    if (evidence.opposite) pending_ = OppositeMotion;
    if (evidence.sustained && pending_ == None) pending_ = OutputMotionOnset;
  }

  Target at(int tick) {
    if (compact_) throw std::invalid_argument("joint motion requires explicit decision time");
    return advance(tick);
  }
  Target at_observed(int tick, double now) {
    if (!compact_ || !std::isfinite(now) || now<start_ || (decision_ && now<*decision_) ||
        now<start_+tick*step-1e-9 || now>start_+tick*step+.001+1e-9 ||
        tick!=next_tick_ || tick<0 || tick>maximum_ticks)
      throw std::invalid_argument("joint motion decision chronology/schedule");
    const auto support=compact_->evidence(now);
    if (have_sample_ && last_receive_>now) throw std::invalid_argument("native support from the future");
    if (have_sample_ && last_receive_>start_+tick*step+.001)
      throw std::invalid_argument("native support beyond source schedule");
    const bool native_fresh=have_sample_ && now-last_receive_<.020;
    const bool joint=native_fresh && output_->evidence().sustained && support.supported;
    if (brake_tick_<0) {
      if (pending_==OutputMotionOnset && !joint) pending_=None;
      if (pending_==None && joint) pending_=OutputMotionOnset;
    }
    const auto target=advance(tick);decision_=now;return target;
  }
 private:
  Target advance(int tick) {
    if (tick != next_tick_ || tick < 0 || tick > maximum_ticks)
      throw std::invalid_argument("consecutive finite source ticks required");
    if (have_sample_ && last_receive_ > start_ + tick * step + .001)
      throw std::invalid_argument("feedback from the future");
    ++next_tick_;
    if (brake_tick_ < 0 && (pending_ != None || tick >= prefix_ticks + ramp_ticks)) {
      brake_tick_ = tick;
      reason_ = pending_ == None ? NoOnset : pending_;
    }
    Phase phase = tick < prefix_ticks ? Settle : Ramp;
    int phase_tick = tick;
    if (brake_tick_ >= 0) {
      phase = tick - brake_tick_ >= brake_ticks ? Done : Brake;
      phase_tick = tick - brake_tick_;
    }
    const int neutral[4] = {2049, 2048, 2048, 2049};
    const int rise = phase == Ramp ? 1 + (tick - prefix_ticks) / 20 : 0;
    if (profile_ == Historical491128) {
      // Opposite native velocity/FF pairs cancel static bias for equal holds.
      // This is an encoding property, not physical impulse or passivity.
      const bool c_positive_velocity = phase_tick % 2;
      const bool a_positive_velocity = tick % 2;
      return {phase, (c_positive_velocity ? 2047 : 2048) + direction_ * rise,
              128, reason_, c_positive_velocity ? 2048 : 2047,
              a_positive_velocity ? 2048 : 2047, 491,
              a_positive_velocity ? 2046 : 2049};
    }
    return {phase, neutral[phase_tick % 4] + direction_ * rise, damping_code, reason_};
  }
 public:
  int brake_tick() const { return brake_tick_; }
  Reason reason() const { return reason_; }
  // The caller must supply independently fresh C feedback and a checked finite
  // travel budget. This is a conservative stop, never an A-motion witness.
  void brake_for_travel_reserve() {
    if (observed_direction_ == direction_)
      throw std::invalid_argument("travel reserve belongs to opposed A candidate");
    if (brake_tick_ < 0) pending_ = TravelReserve;
  }

 private:
  double start_, origin_;
  int direction_, observed_direction_, next_tick_{0}, brake_tick_{-1};
  Profile profile_;
  Witness witness_;
  std::optional<OutputMotion> output_;
  std::optional<CompactMotion> compact_;
  std::optional<double> decision_;
  bool have_sample_{false};
  uint64_t last_sequence_{0};
  double last_receive_{0}, last_position_{0}, last_velocity_{0}, crossing_{0};
  int position_samples_{0}, velocity_samples_{0};
  Reason pending_{None}, reason_{None};
};
}  // namespace c_onset_probe
