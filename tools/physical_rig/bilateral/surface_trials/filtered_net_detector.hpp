#pragma once

#include "dm_motor_bilateral_control/net_unloading_memory.hpp"
#include <cmath>
#include <stdexcept>

namespace surface_research
{
struct FilteredNetDetectorStep {double memory; double play; double detector;};

// Research-only: filter the unloading detector, not the spring's raw error.
// Fixed existing feedback timescale; no tuning or passivity assertion.
inline FilteredNetDetectorStep filtered_net_detector(
  double free_state, double error, double previous_play, double previous_detector, double dt)
{
  if (!std::isfinite(free_state) || !std::isfinite(error) ||
    !std::isfinite(previous_play) || !std::isfinite(previous_detector) ||
    !std::isfinite(dt) || dt <= 0. || dt > .020 + 1e-12)
  {throw std::invalid_argument("Finite filtered detector state and 0<dt<=20ms required");}
  const double detector = previous_detector - std::expm1(-dt/.008)*(error-previous_detector);
  const auto step = net_unloading_memory(free_state, detector, previous_play);
  return {step.memory, step.play, detector};
}
}  // namespace surface_research
