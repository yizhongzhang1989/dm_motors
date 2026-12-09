#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace dm_motor_bilateral_control::overrun_range
{
inline constexpr const char * profile = "surface_overrun_range_v1";

inline void validate(double k, double local, double coupling)
{
  if (!std::isfinite(k) || k < 20. || k > 1000. ||
    !std::isfinite(local) || local < .25 || local > 1.5 ||
    !std::isfinite(coupling) || coupling < 0. || coupling > .35)
  {throw std::invalid_argument("Overrun range requires K20..1000/B.25..1.5/D0...35");}
}

// Continuous candidate schedule. K200 exactly retains the measured HF45 law.
// This coefficient map does not qualify closed-loop stability or lightness.
inline double high(double k)
{
  validate(k, .5, .25);
  if (k <= 35.) {return k;}
  if (k <= 100.) {return 35.;}
  if (k <= 200.) {return 35. + (k - 100.) / 10.;}
  if (k <= 500.) {return 45. + (k - 200.) / 60.;}
  return 50. + (k - 500.) / 20.;
}

inline double tau(double k)
{
  validate(k, .5, .25);
  return .5 + std::max(0., k - 500.) / 500.;
}
}  // namespace dm_motor_bilateral_control::overrun_range
