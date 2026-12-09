#pragma once
#include "dm_motor_bilateral_control/bilateral.hpp"

namespace surface_research {
// Experimental, opt-in shaping of the complete B command at one accepted
// feedback sample. This is not a future-velocity or mechanical stability bound.
// The independent 0.8 native admission and actual raw-feedback guards remain.
inline bool budget_free_slave_effort(
    dm_motor_bilateral_control::Output &output, double weight,
    const std::array<dm_motor_bilateral_control::Sample,2> &latest,
    const std::array<dm_motor_bilateral_control::AxisLimits,2> &limits) {
  if (!std::isfinite(weight) || weight<0. || weight>1.)
    throw std::invalid_argument("Invalid free-slave effort weight");
  if (weight==1.) return false; // Preserve the exact full-contact law.
  auto &target=output.targets[1];const auto &axis=limits[1];
  axis.validate();
  if (target.kp!=0. || !std::isfinite(latest[1].velocity))
    throw std::invalid_argument("Free-slave effort budget requires finite P0 feedback");
  const double step=2.*axis.mapping.t/4095.;
  const double limit=.64+.16*weight;
  // Reserve one feedforward code for encoding headroom. The current broker
  // applies residual rounding to A only; this B margin is conservative.
  const double inner=limit-step;
  if (!(inner>0.) || !std::isfinite(inner))
    throw std::invalid_argument("Unrepresentable free-slave effort budget");
  auto encode=[&](double feedforward) {
    const dm_motor::Command native{axis.direction*(target.p-axis.offset),
      axis.direction*target.v,target.kp,target.kd,axis.direction*feedforward};
    dm_motor::validate_command(native,axis.mapping,axis.command);
    return dm_motor::decode_mit(dm_motor::mit_frame(2,native,axis.mapping),axis.mapping);
  };
  const auto original=encode(target.t);
  const double passive=original.kd*(original.v-axis.direction*latest[1].velocity);
  const double before=passive+original.t;
  if (!std::isfinite(before)) throw std::runtime_error("Nonfinite B effort");
  if (std::abs(before)<=inner) return false;
  const bool positive=before>0.;
  const double boundary=(positive?inner:-inner)-passive;
  const double raw_code=positive?std::floor((boundary+axis.mapping.t)/step):
                                 std::ceil((boundary+axis.mapping.t)/step);
  if (!std::isfinite(raw_code) || raw_code<0. || raw_code>4095.)
    throw std::runtime_error("B effort budget exceeds representable feedforward");
  int code=static_cast<int>(raw_code);
  for(int attempt=0;attempt<4;++attempt) {
    if(code<0 || code>4095) break;
    // Choose the interior of the intended floor-code cell, including axis sign.
    const double native_request=(code+.5)*step-axis.mapping.t;
    const double request=axis.direction*native_request;
    const auto decoded=encode(request);
    const double after=decoded.kd*(decoded.v-axis.direction*latest[1].velocity)+decoded.t;
    if (std::isfinite(after) && std::abs(after)<=inner && after*before>=0. &&
        std::abs(after)<=std::abs(before)) {
      target.t=request;
      output.estimated_torque[1]=axis.direction*after;
      // Component/raw fields retain their original nominal meanings; final
      // targets and estimated_torque describe this shaped command.
      return true;
    }
    code+=positive?-1:1;
  }
  throw std::runtime_error("No same-sign encoded B effort inside selected budget");
}
} // namespace surface_research
