#pragma once
#include "dm_motor_bilateral_control/bilateral.hpp"

namespace surface_research {
// A reference for commanded actuator effort, not electrical disable or a
// calibrated passive-hand-force baseline. Full contact is unchanged; the
// existing transition spring is tapered a second time by this explicit mode.
inline void taper_free_master_effort(
    dm_motor_bilateral_control::Output &output, double weight,
    const std::array<dm_motor_bilateral_control::Sample, 2> &latest,
    const std::array<dm_motor_bilateral_control::AxisLimits, 2> &limits) {
  if (!std::isfinite(weight) || weight < 0. || weight > 1.)
    throw std::invalid_argument("Invalid free-master contact weight");
  if (weight == 1.) return;
  auto &target = output.targets[0];
  const auto &axis = limits[0];
  if (target.kp != 0.)
    throw std::invalid_argument("Free-master reference requires differential P0");
  target.kd *= weight;
  target.t *= weight;
  const dm_motor::Command native{
      axis.direction * (target.p - axis.offset), axis.direction * target.v,
      target.kp, target.kd, axis.direction * target.t};
  dm_motor::validate_command(native, axis.mapping, axis.command);
  const auto decoded = dm_motor::decode_mit(
      dm_motor::mit_frame(1, native, axis.mapping), axis.mapping);
  // In the free region kp=kd=t(requested)=0. MIT floor encoding still gives
  // native feedforward -mapping.t/4095. Preserve and report that residual.
  output.estimated_torque[0] = axis.direction *
      (decoded.kd * (decoded.v - axis.direction * latest[0].velocity) + decoded.t);
  output.raw_torque[0] *= weight;
  output.coupling_torque[0] *= weight;
  output.friction_torque[0] *= weight;
  output.disturbance_torque[0] *= weight;
  output.quantization_torque[0] *= weight;
  output.protocol_saturated[0] =
      std::abs(output.estimated_torque[0]) > axis.mapping.t;
  if (!std::isfinite(output.estimated_torque[0]))
    throw std::runtime_error("Free-master encoded effort is nonfinite");
  // The caller must retain the original independent per-axis native effort
  // admission using the final targets and the exact accepted raw feedback.
}
}  // namespace surface_research
