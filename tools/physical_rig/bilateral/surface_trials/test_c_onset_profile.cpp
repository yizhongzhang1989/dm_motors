#include "c_onset_probe.hpp"
#include "known_free_send_model.hpp"
#include <cassert>
#include <iostream>

using namespace c_onset_probe;
unsigned velocity_code(const dm_motor::Frame& f) { return f.data[2] * 16 + (f.data[3] >> 4); }
unsigned torque_code(const dm_motor::Frame& f) { return (f.data[6] & 15) * 256 + f.data[7]; }
int main(int argc, char** argv) {
  assert(argc == 2);
  const dm_motor::Mapping mapping{12.5, 50., 10.};
  size_t checked = 0;
  for (int direction : {-1, 1}) {
    Policy policy(0., 0., direction, Historical491128);
    surface_research::KnownFreeSendModel residual(std::string(argv[1]) + (direction == 1 ? "/positive.csv" : "/negative.csv"), true);
    double prior_a = 0., prior_c = 0.;
    for (int tick = 0; tick < maximum_ticks; ++tick) {
      const auto target = policy.at(tick);
      dm_motor::Command a, c;
      a.v = (target.a_velocity_code + .5) * 100 / 4095. - 50.;
      a.kd = (target.a_damping_code + .5) * 5 / 4095.;
      a.t = target.a_torque_code * 20. / 4095. - 10.;
      c.v = (target.velocity_code + .5) * 100 / 4095. - 50.;
      c.kd = (target.damping_code + .5) * 5 / 4095.;
      c.t = (target.torque_code + .5) * 20 / 4095. - 10.;
      const int clock_tick = 3200 + tick * 64;
      dm_motor_bilateral_control::Sample sample{clock_tick / 32000., 0., 0., 0., uint64_t(tick + 1)};
      const auto af = residual.apply(dm_motor::mit_frame(1, a, mapping), a, sample, 0., clock_tick, clock_tick, true);
      const auto cf = dm_motor::mit_frame(3, c, mapping);
      assert(velocity_code(af) == unsigned(target.a_velocity_code) && torque_code(af) == unsigned(target.a_torque_code));
      assert(velocity_code(cf) == unsigned(target.velocity_code) && torque_code(cf) == unsigned(target.torque_code));
      const auto ad = dm_motor::decode_mit(af, mapping), cd = dm_motor::decode_mit(cf, mapping);
      assert(ad.kp == 0 && cd.kp == 0 && ad.kd == 491 * 5. / 4095 && cd.kd == 128 * 5. / 4095);
      for (double v : {-.5, 0., .5}) {
        assert(std::abs(ad.kd * (ad.v - v) + ad.t) < .31);
        assert(std::abs(cd.kd * (cd.v - v) + cd.t) < .44);
      }
      const double a_bias = ad.kd * ad.v + ad.t, c_bias = cd.kd * cd.v + cd.t;
      if (tick % 2) {
        const double rise = target.phase == Ramp ? direction * (1 + (tick - prefix_ticks) / 20) * 20. / 4095. : 0.;
        assert(std::abs((prior_a + a_bias) / 2) < 2e-14);
        assert(std::abs((prior_c + c_bias) / 2 - rise) < 2e-14);
      }
      prior_a = a_bias; prior_c = c_bias; ++checked;
    }
    assert(policy.at(maximum_ticks).phase == Done);
    residual.withdraw(3200 + maximum_ticks * 64);
  }
  std::cout << checked << " paired-profile rows: exact A residual/C floor codes, full-native bounds and equal-hold bias identities passed\n";
}
