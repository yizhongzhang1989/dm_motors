#pragma once
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Additional opt-in restrictions; existing parameter and geometry validation
// still applies. The original 20/40 profiles do not use this experiment.
struct FreePositionGain80Profile {
  bool enabled, tunable, extra_b_damping, leader_velocity, rest_unloading;
  bool master_zero_effort, slave_effort_budget, net_unloading;
  double master_residual_damping;
};

inline void validate_free_position_gain80(double gain, const FreePositionGain80Profile& p) {
  if (gain != 80.) return;
  if (!(p.enabled && p.tunable && p.extra_b_damping && p.leader_velocity &&
        p.rest_unloading && p.master_zero_effort && p.slave_effort_budget &&
        p.net_unloading && std::isfinite(p.master_residual_damping) &&
        p.master_residual_damping == .1))
    throw std::invalid_argument("Free gain80 requires the complete bounded Leader/rest/master-residual/B-budget profile");
}
} // namespace surface_research
