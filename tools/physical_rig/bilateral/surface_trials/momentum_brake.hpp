#pragma once
#include <array>
#include <cmath>
#include <stdexcept>
namespace surface_research {
// Offline finite-stop candidate. Opposed A/C shaft strain is qA+qC.
// Ideal torque/J is equal and opposite; power is -rate*(Ja+Jc)*vm^2.
// Inertia-ratio error loses strain cancellation, but this ideal power identity
// still holds with the fixed positive weights. Delays, unequal actuator
// responses and quantization are NOT covered by the identity.
struct MomentumBrake {
  static constexpr double ja=.00321590732034782;
  static constexpr double jc=.0029449522510387724;
  static constexpr double rate=20.;
  static double velocity(double va,double vc) {
    if(!std::isfinite(va)||!std::isfinite(vc))throw std::invalid_argument("Finite paired velocities required");
    return (ja*va-jc*vc)/(ja+jc);
  }
  static std::array<double,2> torques(double va,double vc) {
    const double v=velocity(va,vc);return {-ja*rate*v,jc*rate*v};
  }
};
}
