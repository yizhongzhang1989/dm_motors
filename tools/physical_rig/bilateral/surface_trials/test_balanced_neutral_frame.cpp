#include "balanced_neutral_frame.hpp"
#include <cassert>
#include <cmath>
#include <iostream>

template<class F> void rejects(F f)
{
  bool rejected = false;
  try {f();} catch (const std::invalid_argument &) {rejected = true;}
  assert(rejected);
}

int main()
{
  dm_motor::Mapping mapping{12.5, 50., 10.};
  const auto zero = dm_motor::mit_frame(3, {}, mapping);
  const double half_bin = 10. / 4095.;
  double sum = 0.;
  for (uint64_t i = 0; i < 1000; ++i) {
    const auto frame = surface_research::balanced_neutral_frame(zero, i);
    const auto decoded = dm_motor::decode_mit(frame, mapping);
    assert(decoded.kp == 0. && decoded.kd == 0.);
    assert(std::abs(decoded.t - (i % 2 ? half_bin : -half_bin)) < 1e-14);
    assert(frame.id == zero.id && frame.length == zero.length);
    for (size_t j = 0; j < 6; ++j) {assert(frame.data[j] == zero.data[j]);}
    sum += decoded.t;
    if (i % 2) {assert(std::abs(sum) < 1e-11);}
  }
  // Original model: fifty 2 ms holds followed by one 1 ms hold before FD.
  // Keep the odd final hold and its residual impulse; never round it to zero.
  double impulse = 0.;
  for (uint64_t i = 0; i < 51; ++i) {
    auto d = dm_motor::decode_mit(surface_research::balanced_neutral_frame(zero, i), mapping);
    impulse += d.t * (i == 50 ? .001 : .002);
  }
  assert(std::abs(impulse + half_bin * .001) < 1e-14);
  for (size_t j = 0; j < 8; ++j) {
    auto bad = zero; bad.data[j] ^= 1;
    rejects([&] {surface_research::balanced_neutral_frame(bad, 0);});
  }
  for (int field = 0; field < 5; ++field) {
    auto bad = zero;
    if (field == 0) {bad.id = 2;}
    if (field == 1) {bad.length = 7;}
    if (field == 2) {bad.channel = 1;}
    if (field == 3) {bad.fd = true;}
    if (field == 4) {bad.brs = true;}
    rejects([&] {surface_research::balanced_neutral_frame(bad, 1);});
  }
  std::cout << "1000 exact decoded neutral frames; 13 invalid frames rejected; "
            << "101 ms command impulse " << impulse << " Nm*s (not motor work)\n";
}
