#pragma once
#include "dm_motor_bilateral_control/bilateral.hpp"

namespace surface_research {
// A reference for commanded actuator effort, not electrical disable or a
// calibrated passive-hand-force baseline. Full contact is unchanged; the
// existing transition spring is tapered a second time by this explicit mode.
inline void taper_free_master_effort(
    dm_motor_bilateral_control::Output &output, double weight,
    const std::array<dm_motor_bilateral_control::Sample, 2> &latest,
    const std::array<dm_motor_bilateral_control::AxisLimits, 2> &limits,
    double residual_damping = 0.) {
  if (!std::isfinite(residual_damping) || residual_damping < 0. || residual_damping > .1)
    throw std::invalid_argument("Free-master residual damping must be in [0, 0.1]");
  if (!std::isfinite(weight) || weight < 0. || weight > 1.)
    throw std::invalid_argument("Invalid free-master contact weight");
  if (weight == 1.) return;
  auto &target = output.targets[0];
  const auto &axis = limits[0];
  if (target.kp != 0.)
    throw std::invalid_argument("Free-master reference requires differential P0");
  target.kd *= weight;
  target.t *= weight;
  if (residual_damping > 0.) {
    // Preserve the existing velocity-drive term while adding a zero-velocity
    // damper. This is nominal passivity only: codec bias is reported below.
    // Caller scales the residual by the admitted recovery scale.
    const double prior_kd = target.kd;
    target.kd += residual_damping * (1. - weight);
    if (target.kd > 0.) target.v = prior_kd * target.v / target.kd;
  }
  const dm_motor::Command native{
      axis.direction * (target.p - axis.offset), axis.direction * target.v,
      target.kp, target.kd, axis.direction * target.t};
  dm_motor::validate_command(native, axis.mapping, axis.command);
  const auto decoded = dm_motor::decode_mit(
      dm_motor::mit_frame(1, native, axis.mapping), axis.mapping);
  // Free feedforward remains zero as requested. MIT floor encoding introduces
  // velocity and feedforward bias; report final encoded effort, not nominal zero.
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
