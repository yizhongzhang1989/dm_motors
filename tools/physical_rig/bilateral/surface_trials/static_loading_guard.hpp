#pragma once
#include <cmath>
#include <initializer_list>
#include <stdexcept>

namespace surface_research {
// Conservative instantaneous MIT estimate from the latest compact feedback.
// This is a publication gate, not calibrated torque or a device hard limit.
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
  // Allow a whole code for each requested quantity, plus measured-position
  // motion since acquisition at the existing .5 rad/s supervised speed bound.
  return (kp+500./4095.)*(std::abs(p-measured_p)+25./65535.+.5*age) +
         (kd+5./4095.)*(std::abs(v-measured_v)+100./4095.) + std::abs(ff)+20./4095.;
}

inline double admit_static_loading(double p, double v, double kp, double kd, double ff,
  double measured_p, double measured_v, double age)
{
  const double bound=static_loading_bound(p,v,kp,kd,ff,measured_p,measured_v,age);
  // Leave .10 Nm below the independent .8 Nm live estimate gate. Do not clip
  // or silently change the prescribed position trajectory on a rejection.
  if (bound > .70) {throw std::runtime_error("static prepublication torque estimate exceeds .70 Nm");}
  return bound;
}
}
