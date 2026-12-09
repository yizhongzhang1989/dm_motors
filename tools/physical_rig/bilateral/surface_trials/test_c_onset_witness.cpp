#include "c_onset_probe.hpp"
#include <cassert>
#include <iostream>

using namespace c_onset_probe;
int main() {
  for (int direction : {-1, 1}) {
    Policy quiet(0., 0., direction, Historical491128, OpposedAAxisOnset);
    for (int tick = 0; tick <= maximum_ticks; ++tick) {
      quiet.observe(tick * step, tick + 1, 0., -50. / 4095.);
      const auto target = quiet.at(tick);
      if (tick >= prefix_ticks && tick < prefix_ticks + ramp_ticks) {
        assert(target.phase == Ramp && target.reason == None);
        assert(target.torque_code == (tick % 2 ? 2047 : 2048) +
                                     direction * (1 + (tick - prefix_ticks) / 20));
      }
    }
    assert(quiet.reason() == NoOnset);
    Policy moving(0., 0., direction, Historical491128, OpposedAAxisOnset);
    Policy reverse(0., 0., direction, Historical491128, OpposedAAxisOnset);
    for (int tick = 0; tick <= 110; ++tick) {
      const double travel = tick < 100 ? 0. : 4 * position_bin;
      moving.observe(tick * step, tick + 1, -direction * travel, -50. / 4095.);
      reverse.observe(tick * step, tick + 1, direction * travel, -50. / 4095.);
      const auto m = moving.at(tick), r = reverse.at(tick);
      if (tick < 110) assert(m.reason == None);
      else assert(m.reason == PositionOnset && m.phase == Brake);
      if (tick >= 100) assert(r.reason == OppositeMotion && r.phase == Brake);
    }
    assert(moving.brake_tick() == 110 && reverse.brake_tick() == 100);
    Policy reserve(0., 0., direction, Historical491128, OpposedAAxisOnset);
    for (int tick = 0; tick <= 352; ++tick) {
      reserve.observe(tick * step, tick + 1, 0., -50. / 4095.);
      if (tick >= 100) reserve.brake_for_travel_reserve();
      const auto target = reserve.at(tick);
      if (tick >= 100) assert(target.reason == TravelReserve);
      if (tick == 352) assert(target.phase == Done);
    }
    assert(reserve.brake_tick() == 100);
  }
  bool rejected = false;
  try { Policy invalid(0., 0., 1, Legacy327, OpposedAAxisOnset); }
  catch (const std::invalid_argument&) { rejected = true; }
  assert(rejected);
  std::cout << "opposed A witness: stationary A cannot qualify, signed sustained motion and reverse stop verified\n";
}
