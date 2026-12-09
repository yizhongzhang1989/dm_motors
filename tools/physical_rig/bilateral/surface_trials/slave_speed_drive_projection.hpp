#pragma once
#include "dm_motor_bilateral_control/bilateral.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research {

// Research candidate, not a verified physical speed limit. A delayed velocity
// observation does not establish passivity at the later actuator sample.
// This removes drive in the direction of B motion without changing native D.
inline double project_slave_drive(dm_motor_bilateral_control::Output & output,
    const dm_motor_bilateral_control::Sample & sample,
    const dm_motor_bilateral_control::AxisLimits & axis, double contact_weight) {
  axis.validate();
  if (!std::isfinite(sample.velocity) || !std::isfinite(contact_weight) ||
      contact_weight < 0. || contact_weight > 1.)
    throw std::invalid_argument("Finite B velocity and contact weight in 0..1 required");
  const double velocity=sample.velocity+axis.direction*axis.mapping.v/4095.;
  const double x=std::clamp((std::abs(velocity)-.10)/.05,0.,1.);
  const double fraction=(1.-contact_weight)*x*x*(3.-2.*x);
  if (fraction==0.) return 0.;
  auto & target=output.targets[1];
  const auto encode=[&](const dm_motor::Command & command) {
    const dm_motor::Command native{axis.direction*(command.p-axis.offset),
      axis.direction*command.v,command.kp,command.kd,axis.direction*command.t};
    dm_motor::validate_command(native,axis.mapping,axis.command);
    return dm_motor::mit_frame(2,native,axis.mapping);
  };
  const auto before=encode(target);
  const auto decoded=dm_motor::decode_mit(before,axis.mapping);
  if (decoded.kp!=0.) throw std::invalid_argument("Drive projection requires native P0");
  const double native_sign=(velocity>0.?1.:-1.)*axis.direction;
  const double drive=decoded.t+decoded.kd*decoded.v;
  if (drive*native_sign<=0.) return 0.;
  const double bin=2*axis.mapping.t/4095.;
  const double removal=std::ceil(drive*native_sign*fraction/bin);
  if (!std::isfinite(removal) || removal<1. || removal>4095.)
    throw std::invalid_argument("Drive projection exceeds native FF headroom");
  const int original=((before.data[6]&15)<<8)|before.data[7];
  const int next=original-int(native_sign)*int(removal);
  if (next<0 || next>4095)
    throw std::invalid_argument("Drive projection has no encodable FF solution");
  auto proposed=target;
  proposed.t=axis.direction*(next==4095?axis.mapping.t:-axis.mapping.t+(next+.5)*bin);
  const auto after=encode(proposed);
  for (unsigned i=0;i<6;++i)
    if (before.data[i]!=after.data[i]) throw std::runtime_error("Projection changed non-FF bytes");
  if ((before.data[6]&240)!=(after.data[6]&240) ||
      (((after.data[6]&15)<<8)|after.data[7])!=next)
    throw std::runtime_error("Projection native code mismatch");
  const auto actual=dm_motor::decode_mit(after,axis.mapping);
  const double new_drive=actual.t+actual.kd*actual.v;
  if (new_drive*native_sign>drive*native_sign*(1.-fraction)+1e-11)
    throw std::runtime_error("Projection increased directed drive");
  const double correction=axis.direction*(actual.t-decoded.t);
  // Commit only after the encoded command and its direction are verified.
  target=proposed;
  output.estimated_torque[1]+=correction;
  output.raw_torque[1]+=correction;
  return correction;
}
}  // namespace surface_research
