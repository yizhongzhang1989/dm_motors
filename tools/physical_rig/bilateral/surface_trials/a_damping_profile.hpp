#pragma once
#include "plan.hpp"
#include "a_damping_stream_gate.hpp"

namespace a_damping_stream {
constexpr double kd_request = (819. + .5) * 5. / 4095.;
constexpr double ff_request = (2050. + .5) * 20. / 4095. - 10.;
inline void validate_plan(const rig_plan::Plan &plan) {
  if (plan.duration != duration || plan.axes.size() != 1 || plan.axes.begin()->first != 1)
    throw std::invalid_argument("Only the fixed A damping plan is allowed");
  const auto &knots = plan.axes.at(1);
  if (knots.size() != 2 || knots.front().time != 0 || knots.back().time != duration)
    throw std::invalid_argument("Only two constant A damping knots are allowed");
  for (const auto &k : knots) {
    const auto &t = k.target;
    if (t.position != 0 || t.velocity != 0 || t.kp != 0 ||
        t.kd != kd_request || t.torque != ff_request)
      throw std::invalid_argument("A target differs from P0/V2047/D819/FF2050");
  }
}
}  // namespace a_damping_stream
