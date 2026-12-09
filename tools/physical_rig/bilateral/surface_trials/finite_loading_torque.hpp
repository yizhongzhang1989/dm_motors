#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Research conversion for the finite C loader, not admitted to hardware.
// Move the fixed native P164 term into host-computed feedforward. The emitted
// native tuple must use P0/D327/V2047. An old position then affects tracking,
// but cannot create an unbounded native position-spring effort after a stall.
// The algebraic envelope requires |native damping velocity estimate| <= 0.5.
// A physical speed bound implies this only if the internal estimator also
// preserves that bound; this implication is not established for real firmware.
// The caller must retain independent speed/travel/STOP guards, source identity,
// freshness, 26s lifetime, and source-scoped withdrawal.
struct FiniteLoadingTorque {
  static constexpr double kp=164.*500./4095.;
  static constexpr double kd=327.*5./4095.;
  static constexpr double velocity=2047.*100./4095.-50.;
  static constexpr double speed_limit=.5, torque_limit=.8;
  static constexpr double torque_bin=20./4095.;
  struct Output {
    int feedforward_code;
    double requested_torque, encoded_torque, desired_torque, velocity_envelope;
    bool saturated;
  };
  static Output convert(int position_code,double snapshot_native_position,double base_torque) {
    if(position_code<0 || position_code>65535 ||
       !std::isfinite(snapshot_native_position) || std::abs(snapshot_native_position)>12.5 ||
       !std::isfinite(base_torque) || std::abs(base_torque)>.4+1e-12)
      throw std::invalid_argument("Invalid finite loading torque conversion input");
    const double position=position_code*25./65535.-12.5;
    const int base_code=static_cast<int>((base_torque+10.)*4095./20.);
    const double base_encoded=base_code*20./4095.-10.;
    const double desired=base_encoded+kp*(position-snapshot_native_position);
    const double margin=torque_limit-kd*speed_limit;
    const double lower=-margin-kd*velocity, upper=margin-kd*velocity;
    const int first=static_cast<int>(std::ceil((lower+10.)*4095./20.));
    const int last=static_cast<int>(std::floor((upper+10.)*4095./20.));
    if(first<0 || last>4095 || first>last)throw std::logic_error("Empty loading torque envelope");
    // Clamp in floating point before conversion, avoiding integer overflow for
    // large but valid position mismatch. Mid-bin requests round-trip through
    // the driver's floor encoder to the selected feasible native FF code.
    const double desired_code=std::clamp((desired+10.)*4095./20.,double(first),double(last));
    const int code=std::clamp(static_cast<int>(std::llround(desired_code)),first,last);
    const double encoded=code*20./4095.-10.;
    const double request=(code+.5)*20./4095.-10.;
    const double envelope=std::abs(encoded+kd*velocity)+kd*speed_limit;
    if(!std::isfinite(envelope) || envelope>torque_limit+1e-12)
      throw std::logic_error("Encoded loading torque envelope violated");
    return {code,request,encoded,desired,envelope,desired<lower || desired>upper};
  }
};
} // namespace surface_research
