#pragma once
#include "zero_start_spring.hpp"

namespace surface_research {

// Offline known-surface contrast. Retire a slow spring's unused memory only
// where the existing geometric blend fully cancels that spring's actuation.
// An active branch keeps the original response and coefficients. This is not
// a force observation, contact detector, or passivity guarantee.
inline std::array<dm_motor::Command, 2> inactive_spring_reference(
    dm_motor_bilateral_control::SpringResponse& response,
    const std::array<dm_motor::Command, 2>& desired,
    const dm_motor_bilateral_control::CommonTimePositions& positions,
    const dm_motor_bilateral_control::Settings& settings,
    double contact_weight) {
  if (!std::isfinite(contact_weight) || contact_weight < 0. || contact_weight > 1. ||
      !std::isfinite(positions.time) || positions.time < 0. ||
      !std::isfinite(settings.feedback_age) || settings.feedback_age <= 0.)
    throw std::invalid_argument("Invalid inactive-spring observation");
  const auto previous_time = response.time();
  if (previous_time && (positions.time < *previous_time ||
      positions.time - *previous_time > settings.feedback_age + 1e-12))
    throw std::invalid_argument("Inactive spring clock regressed or became stale");

  // Validate on a copy: even an invalid observation on the reset branch must
  // leave the existing response intact. Equal-time calls cannot retire state.
  auto next = response;
  if (next.enabled() && contact_weight == 0. &&
      (!previous_time || positions.time > *previous_time))
    next.reset();
  const auto result = zero_start_reference(next, desired, positions, settings);
  response = next;
  return result;
}

} // namespace surface_research
