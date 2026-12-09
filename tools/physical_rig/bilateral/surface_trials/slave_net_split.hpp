#pragma once
#include "zero_start_spring.hpp"
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Isolated experiment: static stiffness is reciprocal, unloading transients are
// deliberately not. Keep BASE on the master, original NET on the slave.
// The complete pair still passes the original core, codec and native torque gate.
inline std::array<dm_motor::Command,2> slave_net_split_reference(
  dm_motor_bilateral_control::SpringResponse & master,
  dm_motor_bilateral_control::SpringResponse & slave,
  const std::array<dm_motor::Command,2> & desired,
  const dm_motor_bilateral_control::CommonTimePositions & positions,
  const dm_motor_bilateral_control::Settings & settings)
{
  using namespace dm_motor_bilateral_control;
  if (!settings.research_overrun_range || !settings.research_margin_064 ||
    settings.max_torque != 0. || settings.direction != 1 ||
    master.net_unloading_memory_selected() || !slave.net_unloading_memory_selected() ||
    master.parallel_enabled() || slave.parallel_enabled() || master.time()!=slave.time() ||
    master.ratio()!=slave.ratio() || master.transition_time()!=slave.transition_time())
  {throw std::invalid_argument("Split memory requires paired BASE/NET HF50 range without torque scaling");}
  // Commit both response states only after the entire reference is valid.
  auto next_master=master, next_slave=slave;
  const auto base=zero_start_reference(next_master,desired,positions,settings);
  auto net=zero_start_reference(next_slave,desired,positions,settings);
  const auto force=[&](const auto & reference) {
    const double error=(positions.position[0]-reference[0].p)-
      (positions.position[1]-reference[1].p);
    return .64*std::tanh(-settings.stiffness*error/.64);
  };
  net[0].t+=force(base)-force(net);
  if (!std::isfinite(net[0].t) || !std::isfinite(net[1].t))
  {throw std::invalid_argument("Nonfinite split reference");}
  master=next_master;slave=next_slave;
  return net;
}
}  // namespace surface_research
