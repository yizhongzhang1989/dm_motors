#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research {
struct ExtensionIncrement { double x0, x1, dx, fraction; };

// Piecewise-linear spring extension. In one active branch dx is exactly dq;
// subtracting two nearly equal offset-relative extensions can lose that identity.
inline ExtensionIncrement extension_increment(double q0, double q1, double offset, double gap) {
  if (!std::isfinite(q0) || !std::isfinite(q1) || !std::isfinite(offset) ||
      !std::isfinite(gap) || gap < 0) throw std::invalid_argument("Invalid extension inputs");
  const double lower = offset - gap, upper = offset + gap, dq = q1 - q0;
  const auto branch = [=](double q) {return q < lower ? -1 : q > upper ? 1 : 0;};
  const auto value = [=](double q, int side) {return side < 0 ? q - lower : side > 0 ? q - upper : 0.;};
  const int b0 = branch(q0), b1 = branch(q1);
  const double x0 = value(q0, b0), x1 = value(q1, b1);
  double dx, fraction;
  if (b0 == b1) {fraction = b0 == 0 ? 0. : 1.; dx = fraction * dq;}
  else {dx = x1 - x0; fraction = dx / dq;}
  if (!(fraction >= -1e-10 && fraction <= 1 + 1e-10))
    throw std::runtime_error("Invalid discrete coupling extension");
  return {x0, x1, dx, fraction};
}
}  // namespace surface_research
