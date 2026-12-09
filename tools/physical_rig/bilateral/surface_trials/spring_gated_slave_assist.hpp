#pragma once
#include "slave_progress_hold.hpp"

namespace surface_research {
// Model-only active assistance, not friction identification or passivity.
// Inputs are the finite A-progress permission and the already bounded B spring
// torque from the unassisted allocator. No output-encoder position is used.
inline std::array<double,2> spring_gated_slave_assist(double permission,
                                                     double spring_b) {
  constexpr double limit=MasterProgressHold::limit;
  if(!std::isfinite(permission)||!std::isfinite(spring_b)||
     std::abs(permission)>limit+1e-12||std::abs(spring_b)>.64+1e-12)
    throw std::invalid_argument("Spring gate needs bounded permission and allocated spring");
  if(permission==0.)return {0.,0.};
  const double aligned=std::copysign(1.,permission)*spring_b;
  return {0.,permission*std::tanh(std::max(0.,aligned)/limit)};
}
}  // namespace surface_research
