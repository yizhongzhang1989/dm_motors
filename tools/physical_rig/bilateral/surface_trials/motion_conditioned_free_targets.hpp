#pragma once
#include "motion_conditioned_error_bias.hpp"
#include "dm_motor_bilateral_control/known_free_targets.hpp"

namespace surface_research {
struct MotionConditionedOutput {
  dm_motor_bilateral_control::Output output;
  MotionConditionedErrorBias::Step bias;
  bool budget_clipped{}, integration_frozen{};
};

inline MotionConditionedOutput motion_conditioned_free_targets(
    KnownFreeFollower &follower, MotionConditionedErrorBias &bias, bool enabled,
    const std::array<dm_motor::Command,2> &desired,
    const std::array<dm_motor_bilateral_control::Sample,2> &latest,
    const std::array<dm_motor_bilateral_control::AxisLimits,2> &limits,
    const dm_motor_bilateral_control::Settings &settings, double recovery_scale,
    const std::array<double,2> &disturbance,
    const dm_motor_bilateral_control::CommonTimePositions &common,
    const std::array<double,2> &origins,
    const std::array<double,2> &filtered_velocity,
    bool free_master_zero, bool slave_budget, double master_residual) {
  if (!enabled) return {known_free_targets(follower, desired, latest, limits,
      settings, recovery_scale, disturbance, common, origins, filtered_velocity,
      free_master_zero, slave_budget, master_residual), bias.step(), false, false};
  if (!free_master_zero || !slave_budget ||
      follower.velocity_reference() != FreeVelocityReference::Leader)
    throw std::invalid_argument("Bias requires current Leader/free effort contracts");
  auto pending_follower = follower;
  auto pending_bias = bias;
  const double weight = follower.contact_weight(common.position[1]);
  const double error = (common.position[0]-origins[0]) - settings.direction *
      (common.position[1]-origins[1]);
  pending_bias.update(common.time, common.position[0], error, weight, settings.direction);
  if (recovery_scale < 1.) pending_bias.freeze_integration(bias.step().memory);
  const auto baseline = known_free_targets(pending_follower, desired, latest, limits,
      settings, recovery_scale, disturbance, common, origins, filtered_velocity,
      free_master_zero, slave_budget, master_residual);
  auto add = [&](double memory) {
    auto result = baseline;
    const double extra = recovery_scale * (1.-weight) * memory;
    if (extra != 0.) {
      result.targets[1].t += extra;
      result.raw_torque[1] += extra;
      const auto &target = result.targets[1]; const auto &axis = limits[1];
      const dm_motor::Command native{axis.direction*(target.p-axis.offset),
          axis.direction*target.v, target.kp, target.kd, axis.direction*target.t};
      dm_motor::validate_command(native, axis.mapping, axis.command);
      const auto decoded = dm_motor::decode_mit(dm_motor::mit_frame(2,native,axis.mapping),axis.mapping);
      result.estimated_torque[1] = axis.direction *
          (decoded.kd*(decoded.v-axis.direction*latest[1].velocity)+decoded.t);
    }
    return result;
  };
  auto output = add(pending_bias.step().memory);
  bool clipped = budget_free_slave_effort(output, weight, latest, limits);
  bool frozen = false;
  if (clipped && pending_bias.step().integrating) {
    pending_bias.freeze_integration(bias.step().memory);
    output = add(pending_bias.step().memory);
    budget_free_slave_effort(output, weight, latest, limits);
    frozen = true;
  }
  for (double effort : output.estimated_torque)
    if (!std::isfinite(effort) || std::abs(effort) > .8)
      throw std::runtime_error("Complete biased command exceeds original native admission");
  follower = std::move(pending_follower);
  bias = std::move(pending_bias);
  return {output, bias.step(), clipped, frozen};
}
}  // namespace surface_research
