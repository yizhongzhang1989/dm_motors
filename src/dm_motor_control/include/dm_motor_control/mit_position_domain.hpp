#pragma once

#include "dm_motor_control/runtime.hpp"
#include <cmath>

namespace dm_motor
{
// Compact feedback wraps; an MIT position target does not select that turn.
// absolute_position is anchored from motor RID80 by the runtime. P=0 torque
// operation remains valid across turns. This is a domain check, not a torque cap.
inline bool mit_position_domain_valid(const Target & target, const MotorSnapshot & state)
{
  if (target.mode != Mode::Mit || target.kp == 0) {return true;}
  return state.absolute_position_valid && std::isfinite(state.absolute_position) &&
         std::isfinite(state.mapping.p) && state.mapping.p > 0 &&
         std::abs(state.absolute_position) <= state.mapping.p;
}
}  // namespace dm_motor
