#pragma once
#ifndef BOUNDED_REFERENCE_GUARD_HEADER
#define BOUNDED_REFERENCE_GUARD_HEADER "signed_static_loading_guard.hpp"
#endif
#include BOUNDED_REFERENCE_GUARD_HEADER
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research::bounded_unloaded_return {
// External C fixture only; gain selection is fixed by the separate plan validator. No A/B command, integral state or learned offset.
constexpr double bin = 25. / 65535.;
inline double gain(int code) { return (code+.5)*500./4095.; }
constexpr double kd = (2457.5 * 5.) / 4095.;
constexpr double bound_limit = .65; // Original independent guard remains .70.
inline double center(int code) { return -12.5 + (code + .5) * bin; }
struct Result { double position, bound; int code; bool limited; };

inline Result govern(double requested, double measured, double velocity, double age, double kp) {
  const int code = std::isfinite(kp) && kp>=0. && kp<=500. ? int(std::floor(kp*4095./500.)) : -1;
  if(code < 82 || code > 246 || kp != gain(code))
    throw std::runtime_error("Exact selected native P82..P246 gain required");
  // Validate all original guard domains even when the requested point is held.
  const double requested_bound = static_loading_bound(requested, 0., kp, kd, 0., measured, velocity, age);
  const int wanted = int(std::floor((requested + 12.5) / bin));
  if (wanted < 0 || wanted >= 65535 || std::abs(requested-center(wanted)) > 1e-10)
    throw std::runtime_error("Bounded reference requires an exact interior code midpoint");
  const auto bound = [&](int code) {
    return static_loading_bound(center(code), 0., kp, kd, 0., measured, velocity, age);
  };
  if (requested_bound <= bound_limit) return {requested, requested_bound, wanted, false};

  // Never extrapolate beyond the measured/requested segment to cancel damping.
  const int lo = std::max(0, int(std::ceil((std::min(requested, measured)+12.5)/bin-.5-1e-9)));
  const int hi = std::min(65534, int(std::floor((std::max(requested, measured)+12.5)/bin-.5+1e-9)));
  if (lo > hi) throw std::runtime_error("No encoded reference inside measured/requested segment");
  // The unchanged bound is convex in position. kp > its gain uncertainty;
  // its continuous minimum is at cancellation of the nominal P/D terms.
  const double ideal = (measured + kd*velocity/kp + 12.5)/bin-.5;
  int best = std::clamp(int(std::floor(ideal)), lo, hi);
  const int other = std::clamp(int(std::ceil(ideal)), lo, hi);
  if (bound(other) < bound(best)) best = other;
  if (bound(best) > bound_limit)
    throw std::runtime_error("No admissible bounded reference; source must withdraw");

  // Find the closest feasible code to the declared reference, in <=16 steps.
  const int sign = wanted >= best ? 1 : -1;
  int good = 0, bad = std::abs(wanted-best);
  while (bad-good > 1) {
    const int mid = good+(bad-good)/2;
    if (bound(best+sign*mid) <= bound_limit) good = mid;
    else bad = mid;
  }
  const int selected = best+sign*good;
  const double position = center(selected), value = bound(selected);
  if (position < std::min(requested, measured)-1e-12 ||
      position > std::max(requested, measured)+1e-12 || value > bound_limit)
    throw std::runtime_error("Bounded reference postcondition failed");
  return {position, value, selected, selected != wanted};
}
}
