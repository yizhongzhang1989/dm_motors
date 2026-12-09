#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research
{
struct StrainUnloadingMemoryStep {double memory; double play;};

// A one-bin play halfwidth resolves net excursion before stored strain removal.
// Raw error still drives the original spring; play is not a position estimator.
// Encoding margins are not calibrated accuracy. No passivity guarantee.
inline StrainUnloadingMemoryStep strain_unloading_memory(
  double free_state, double error, double previous_play)
{
  if (!std::isfinite(free_state) || !std::isfinite(error) || !std::isfinite(previous_play)) {
    throw std::invalid_argument("Finite net-unloading memory, error and play required");
  }
  constexpr double halfwidth=25./65535.;
  const double play=std::clamp(previous_play,error-halfwidth,error+halfwidth);
  const double delta=play-previous_play;
  if (!std::isfinite(delta)) {throw std::invalid_argument("Net unloading displacement overflow");}
  const bool unloading=(free_state>0 && delta<0) || (free_state<0 && delta>0);
  return {unloading ? std::copysign(std::max(0.,std::abs(free_state)-std::abs(delta)),free_state) : free_state,play};
}
}  // namespace surface_research
