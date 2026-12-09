#include "c_onset_probe.hpp"
#include <cassert>
#include <algorithm>
#include <iostream>
#include <limits>

using namespace c_onset_probe;
template<class F> void rejected(F action) {
  bool caught = false;
  try { action(); } catch (const std::invalid_argument&) { caught = true; }
  assert(caught);
}
int main() {
  for (int direction : {-1, 1}) {
    for (int pattern = 0; pattern < 3; ++pattern) {
      Policy p(0., 0., direction, Historical491128, OpposedAOutputMotion);
      for (int tick = 0; tick <= maximum_ticks; ++tick) {
        double t = tick * step;
        if (tick % 4 == 0) {
          double q = pattern == 0 ? (tick % 8 ? .0002 : -.0002) :
            pattern == 1 ? .01 * std::clamp((t-.1)/.06, 0., 1.) :
            .004 * std::max(0., t-.2);
          p.observe_output(t, tick+1, -direction*q);
        }
        p.at(tick);
      }
      // Quiet noise, prior motion followed by rest, and slow accumulated
      // displacement must not become a current sustained-motion witness.
      assert(p.reason() == NoOnset);
    }
    Policy moving(0., 0., direction, Historical491128, OpposedAOutputMotion);
    int brake = -1;
    for (int tick = 0; tick < maximum_ticks; ++tick) {
      if (tick % 4 == 0)
        moving.observe_output(tick*step,tick+1,-direction*.04*std::max(0.,tick*step-.2));
      auto value=moving.at(tick);
      if (value.phase==Brake && brake<0) brake=tick;
      if (value.phase==Done) { assert(tick==brake+252); break; }
    }
    assert(moving.reason()==OutputMotionOnset && brake*step>=.27 && brake*step<=.34);
    Policy opposite(0.,0.,direction,Historical491128,OpposedAOutputMotion);
    for(int tick=0;tick<200;++tick) {
      if(tick%4==0)opposite.observe_output(tick*step,tick+1,direction*.04*std::max(0.,tick*step-.2));
      opposite.at(tick);
    }
    assert(opposite.reason()==OppositeMotion);
  }
  OutputMotion window(0.,1);
  for(int tick=0;tick<=32;++tick)
    window.observe(tick*.008,tick+1,.04*std::max(0.,tick*.008-.2));
  assert(window.evidence().window && !window.evidence().sustained);
  const auto count=window.evidence().qualifying_samples;
  for(int repeat=0;repeat<100;++repeat)window.observe(.256,33,.04*(.256-.2));
  assert(window.evidence().qualifying_samples==count && !window.evidence().sustained);
  window.observe(.280,34,.04*(.280-.2));
  assert(!window.evidence().window && !window.evidence().sustained);
  rejected([&]{window.observe(.280,34,.4);});
  rejected([&]{window.observe(.279,35,.4);});
  rejected([&]{window.observe(.288,35,std::numeric_limits<double>::quiet_NaN());});
  Policy output(0.,0.,-1,Historical491128,OpposedAOutputMotion);
  rejected([&]{output.observe(0.,1,0.,0.);});
  Policy compact(0.,0.,-1,Historical491128,OpposedAAxisOnset);
  rejected([&]{compact.observe_output(0.,1,0.);});
  Policy reserve(0.,0.,-1,Historical491128,OpposedAOutputMotion);
  for(int tick=0;tick<=352;++tick) {
    if(tick%4==0)reserve.observe_output(tick*step,tick+1,0.);
    if(tick==100)reserve.brake_for_travel_reserve();
    const auto value=reserve.at(tick);
    if(tick>=100)assert(value.reason==TravelReserve);
    if(tick==352)assert(value.phase==Done);
  }
  std::cout << "output witness: unique native position, recent two-window motion, noise/old-motion/slow-motion rejection, gap reset and reserve checked\n";
}
