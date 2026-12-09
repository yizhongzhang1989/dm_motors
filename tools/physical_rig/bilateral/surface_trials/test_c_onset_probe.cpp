#include "c_onset_probe.hpp"
#include <algorithm>
#include <cassert>
#include <iostream>

using namespace c_onset_probe;
int main() {
  for (int direction : {-1, 1}) {
    Policy no_motion(0., 0., direction);
    int peak = 0;
    for (int tick = 0; tick <= maximum_ticks; ++tick) {
      no_motion.observe(tick * step, tick + 1, 0., -50. / 4095.);
      auto target = no_motion.at(tick);
      if (tick == maximum_ticks) assert(target.phase == Done && target.reason == NoOnset);
      else assert(target.phase != Done);
      const double ff = target.torque_code * 20. / 4095. - 10.;
      const double d = target.damping_code * 5. / 4095.;
      for (double v : {-.5, .5}) assert(std::abs(ff + d * (-50. / 4095. - v)) < .56);
      peak = std::max(peak, std::abs(target.torque_code - 2049));
    }
    assert(peak >= 72 && no_motion.brake_tick() == prefix_ticks + ramp_ticks);
    Policy duplicate(0., 0., direction);
    for (int tick = 0; tick < 120; ++tick) {
      if (tick < 101) duplicate.observe(tick * step, tick + 1, tick < 100 ? 0. : direction * 4 * position_bin, -50. / 4095.);
      else duplicate.observe(.2, 101, direction * 4 * position_bin, -50. / 4095.);
      assert(duplicate.at(tick).phase != Brake);
    }
    duplicate.observe(.24, 102, direction * 4 * position_bin, -50. / 4095.);
    assert(duplicate.at(120).phase != Brake); // A 40 ms gap resets the witness.
    for (int tick = 121; tick <= 130; ++tick) {
      duplicate.observe(tick * step, tick - 18, direction * 4 * position_bin, -50. / 4095.);
      const auto target = duplicate.at(tick);
      if (tick < 130) assert(target.phase != Brake);
      else assert(target.reason == PositionOnset);
    }
    bool rejected = false;
    try { duplicate.observe(.26, 112, 1., 0.); } catch (const std::invalid_argument&) { rejected = true; }
    assert(rejected);
    Policy velocity(0., 0., direction);
    for (int tick = 0; tick <= 101; ++tick) {
      velocity.observe(tick * step, tick + 1, 0., -50. / 4095. + (tick >= 100 ? direction * 4 * velocity_bin : 0.));
      const auto target = velocity.at(tick);
      if (tick == 100) assert(target.phase == Ramp);
      if (tick == 101) assert(target.phase == Brake && target.reason == VelocityOnset);
    }
  }
  std::cout << "finite signed schedules, full-native envelope, duplicate rejection and distinct onset witnesses passed\n";
}
