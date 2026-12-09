#pragma once
#include <cmath>
#include <initializer_list>
#include <limits>
#include <stdexcept>

namespace surface_research {
// Prospective source gate. Same uncertainty box and input domains as the
// original guard; opposing nominal spring/damping terms may cancel. This is
// an instantaneous MIT estimate, not calibrated torque or a device limit.
inline double static_loading_bound(double p, double v, double kp, double kd, double ff,
  double measured_p, double measured_v, double age)
{
  for (double x : {p, v, kp, kd, ff, measured_p, measured_v, age}) {
    if (!std::isfinite(x)) {throw std::runtime_error("static guard nonfinite input");}
  }
  if (kp < 0 || kp > 500 || kd < 0 || kd > 5 || std::abs(p) > 12.5 ||
      std::abs(v) > 50 || std::abs(ff) > 10 || std::abs(measured_p) > 12.5 ||
      std::abs(measured_v) > .5 || age < 0 || age >= .006) {
    throw std::runtime_error("static guard range/freshness boundary");
  }
  const long double ep=static_cast<long double>(p)-measured_p;
  const long double ev=static_cast<long double>(v)-measured_v;
  const long double dkp=500.L/4095, dkd=5.L/4095;
  const long double up=25.L/65535+.5L*age, uv=100.L/4095;
  const long double spring=kp*ep, damping=kd*ev;
  // Expand gain/error perturbations. Every uncertainty remains additive;
  // only the known nominal terms use their actual signs.
  const long double uncertainty=(kp+dkp)*up+(kd+dkd)*uv+
    dkp*std::abs(ep)+dkd*std::abs(ev)+20.L/4095;
  const long double candidate=std::abs(spring+damping+ff)+uncertainty;
  // Cover arithmetic cancellation at the scale of the original terms, then
  // round outward. This increases the estimate; it never relaxes admission.
  const long double roundoff=64*std::numeric_limits<long double>::epsilon()*
    (1+std::abs(spring)+std::abs(damping)+std::abs(ff)+uncertainty);
  return std::nextafter(static_cast<double>(candidate+roundoff),
    std::numeric_limits<double>::infinity());
}

inline double admit_static_loading(double p, double v, double kp, double kd, double ff,
  double measured_p, double measured_v, double age)
{
  const double bound=static_loading_bound(p,v,kp,kd,ff,measured_p,measured_v,age);
  if (bound > .70) {throw std::runtime_error("static prepublication torque estimate exceeds .70 Nm");}
  return bound;
}
}
