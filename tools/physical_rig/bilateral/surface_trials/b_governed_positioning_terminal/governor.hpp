#pragma once
#include "plan.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace b_positioning {
struct Governor {
  double accumulator=(2049.+.5)*20./4095.-10.;
  unsigned ticks=0;
  int force_code=2049;
  rig_plan::Target tick(double delivered_velocity) {
    if(!std::isfinite(delivered_velocity)||std::abs(delivered_velocity)>.5)
      throw std::runtime_error("Invalid governor velocity");
    if(ticks>=15000)throw std::runtime_error("Governor emitted tick ceiling");
    accumulator=std::clamp(accumulator+std::clamp(.4*(-.04-delivered_velocity),-.01,.01)*.002,
      (1990.+.5)*20./4095.-10.,(2049.+.5)*20./4095.-10.);
    force_code=std::clamp(int((accumulator+10.)*4095./20.),1990,2049);
    ++ticks;
    return {0.,0.,0.,819.5*5./4095.,(force_code+.5)*20./4095.-10.};
  }
};
} // namespace b_positioning
