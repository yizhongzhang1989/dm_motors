#pragma once
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Prospective research kernel for two known, non-grasped surface contacts.
// This projects the virtual spring reflected to the master, not measured force.
// The caller retains the slave law, native codec, complete-pair effort guard,
// feedback deadlines, geometry limits, and STOP path.
inline double compressive_master_extra_ff(double spring_a, double original_extra_a,
                                         double contact_weight, int outward_a) {
  if (!std::isfinite(spring_a) || !std::isfinite(original_extra_a) ||
      !std::isfinite(contact_weight) || std::abs(spring_a) > .64 ||
      contact_weight < 0. || contact_weight > 1. ||
      (outward_a != 1 && outward_a != -1))
    throw std::invalid_argument("Invalid compressive reflection inputs");
  const double expected = -(1. - contact_weight) * spring_a;
  if (original_extra_a != expected)
    throw std::invalid_argument("Compressive reflection requires original spring-only cancellation");
  // Preserve the original value and floating-point path for free space and
  // compressive reflection. At full contact an outward reflected spring is
  // canceled; through the existing blend the same cancellation precedes the
  // existing master taper. No new gain, clock, integrator, or threshold.
  if (contact_weight == 0. || outward_a * spring_a <= 0.) return original_extra_a;
  return -spring_a;
}
} // namespace surface_research
