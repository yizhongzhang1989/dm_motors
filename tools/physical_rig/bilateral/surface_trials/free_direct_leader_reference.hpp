#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research {
struct FreeDirectLeaderProfile {
  bool enabled, tunable, extra_b_damping, leader_velocity, rest_unloading;
  bool master_zero_effort, slave_effort_budget, net_unloading;
  double gain, master_residual_damping;
};

inline void validate_free_direct_leader(bool selected, const FreeDirectLeaderProfile& p) {
  if (!selected) return;
  if (!(p.enabled && p.tunable && p.extra_b_damping && p.leader_velocity &&
        p.rest_unloading && p.master_zero_effort && p.slave_effort_budget &&
        p.net_unloading && p.gain == 40. && p.master_residual_damping == .1))
    throw std::invalid_argument("Direct leader requires complete free40/rest/master-residual/B-budget profile");
}

// Latest already-admitted feedback only. No prediction, clock or added state.
// The original pending free-rest detector supplies the smooth blending scale.
inline double rest_blended_direct_leader(double filtered, double raw_velocity,
    double mapping_v, int axis_direction, double rest_scale) {
  if (!std::isfinite(filtered) || !std::isfinite(raw_velocity) ||
      !std::isfinite(mapping_v) || mapping_v <= 0. ||
      (axis_direction != 1 && axis_direction != -1) ||
      !std::isfinite(rest_scale) || rest_scale < 0. || rest_scale > 1.)
    throw std::invalid_argument("Finite direct leader inputs and rest scale required");
  if (rest_scale == 0.) return filtered;
  const double centered = std::clamp(raw_velocity + axis_direction*mapping_v/4095.,
                                    -mapping_v, mapping_v);
  const double result = filtered + rest_scale*(centered-filtered);
  if (!std::isfinite(result)) throw std::invalid_argument("Direct leader overflow");
  return result;
}
}  // namespace surface_research
