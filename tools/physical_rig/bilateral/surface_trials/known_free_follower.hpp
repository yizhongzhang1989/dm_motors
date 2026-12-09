#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace surface_research {

struct KnownFreeStep {
  double contact_weight{}, error{}, integral{}, free_spring_b{};
  std::array<double, 2> extra_ff{};
  double extra_velocity_a{};
};

// Offline research component. It assumes TWO explicitly known surface positions.
// Unknown objects in the declared free region invalidate that assumption.
// At full contact weight the original bilateral target is exactly unchanged.
// In free space A has no reflected spring. B uses the historical K20 (optional
// PI), or the fixed offline K100/no-PI contrast. Neither selects hardware.
// This is an active, asymmetric controller, not calibrated friction cancellation.
class KnownFreeFollower {
 public:
  KnownFreeFollower(double lower, double upper, bool integral_enabled,
      double free_gain=20.)
  : lower_(lower), upper_(upper), free_gain_(free_gain), integral_enabled_(integral_enabled) {
    if (!std::isfinite(lower) || !std::isfinite(upper) || upper-lower <= .1)
      throw std::invalid_argument("Known separated surfaces required");
    if ((free_gain != 20. && free_gain != 100.) || (free_gain==100. && integral_enabled))
      throw std::invalid_argument("Only historical K20 or fixed K100/no-PI contrast permitted");
  }

  double contact_weight(double position_b) const {
    if (!std::isfinite(position_b)) throw std::invalid_argument("Finite B position required");
    const double clearance=std::min(position_b-lower_, upper_-position_b);
    if (clearance >= .05) return 0.;
    if (clearance <= .02) return 1.;
    const double x=(.05-clearance)/.03;
    return x*x*(3.-2.*x);
  }

  KnownFreeStep update(double time, const std::array<double, 2>& position,
      const std::array<double, 2>& origins, const std::array<double, 2>& filtered_velocity,
      const std::array<double, 2>& base_spring, double native_d,
      double coupling_d, int direction) {
    if (!std::isfinite(time) || time < 0 || !std::isfinite(native_d) || native_d <= 0 ||
        !std::isfinite(coupling_d) || coupling_d < 0 || coupling_d > native_d ||
        (direction != 1 && direction != -1) ||
        (seen_ && (time < time_ || time-time_ > .020+1e-12)))
      throw std::invalid_argument("Invalid known-free update clock/gains/direction");
    for (const auto& values : {position, origins, filtered_velocity, base_spring})
      for (double value : values)
        if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite known-free input");
    const double error=(position[0]-origins[0])-direction*(position[1]-origins[1]);
    const double weight=contact_weight(position[1]);
    if (!std::isfinite(error)) throw std::invalid_argument("Known-free error overflow");
    if (seen_ && time==time_ && (error != error_ || weight != weight_))
      throw std::invalid_argument("Common-time position changed without a new timestamp");
    double next=integral_;
    if (seen_ && time>time_) {
      const double dt=time-time_;
      if (weight==0. && integral_enabled_)
        next=std::clamp(next+direction*100.*dt*.5*(error_+error),-.2,.2);
      else
        next*=std::exp(-dt/.1);
    }
    if (!integral_enabled_) next=0.;
    KnownFreeStep result;
    result.contact_weight=weight; result.error=error; result.integral=next;
    result.free_spring_b=direction*.64*std::tanh(free_gain_*error/.64);
    if (weight<1.) {
      result.extra_ff[0]=-(1.-weight)*base_spring[0];
      result.extra_ff[1]=(1.-weight)*(result.free_spring_b-base_spring[1]+next);
      result.extra_velocity_a=(1.-weight)*coupling_d/native_d*
        (filtered_velocity[0]-direction*filtered_velocity[1]);
    }
    if (!std::isfinite(next) || !std::isfinite(result.free_spring_b) ||
        !std::isfinite(result.extra_ff[0]) || !std::isfinite(result.extra_ff[1]) ||
        !std::isfinite(result.extra_velocity_a))
      throw std::invalid_argument("Known-free proposal overflow");
    // Validate the entire proposal before changing state. The caller must pass
    // the complete pair through the original codec and native torque guard.
    integral_=next; error_=error; weight_=weight; time_=time; seen_=true;
    return result;
  }

  void reset() {integral_=error_=weight_=time_=0.;seen_=false;}
  double integral() const {return integral_;}
  double time() const {return time_;}

 private:
  double lower_, upper_, free_gain_;
  bool integral_enabled_;
  double integral_{}, error_{}, weight_{}, time_{};
  bool seen_{};
};

} // namespace surface_research
