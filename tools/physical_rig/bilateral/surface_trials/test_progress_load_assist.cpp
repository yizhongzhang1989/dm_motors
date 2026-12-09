#include "progress_load_assist.hpp"

#include <cassert>
#include <iostream>
#include <limits>

using surface_research::ProgressLoadAssist;

template<class F> void rejects(F action)
{
  bool rejected = false;
  try {action();} catch (const std::invalid_argument &) {rejected = true;}
  assert(rejected);
}

int main()
{
  const double bin = ProgressLoadAssist::position_bin;
  ProgressLoadAssist rest, one_stuck, opposed, moving, mirror;
  double last = 0.;
  for (int i = 0; i < 1000; ++i) {
    const double t = i/500.;
    // One-bin encoder chatter and arbitrary same-sign velocity are insufficient.
    assert(rest.update(t, {8.+(i%2)*bin, -334.+((i/3)%2)*bin}, .1, .1, .5, .5) == 0.);
    assert(one_stuck.update(t, {8.+.02*t, -334.}, .02, .02, .5, .5) == 0.);
    assert(opposed.update(t, {8.+.02*t, -334.-.02*t}, .02, .02, .5, .5) == 0.);
    const std::array<double, 2> q{8.+.02*t, -334.+.02*t};
    last = moving.update(t, q, .02, .02, .2, .5);
    const double other = mirror.update(t, {-q[0], -q[1]}, -.02, -.02, -.2, .5);
    assert(last >= 0. && last < .06 && std::abs(last+other) < 1e-14);
    if (t < .12) {assert(last == 0.);}
    if (t > .14) {assert(last > .055);}
    assert(moving.update(t, q, .02, .02, .2, .5) == last);
    assert(moving.update(t, q, .02, .02, .2, 0.) == 0.);
    assert(moving.update(t, q, .02, .02, 0., .5) == 0.);
    assert(moving.update(t, q, 0., .02, .2, .5) == 0.);
    assert(moving.update(t, q, -.02, .02, .2, .5) == 0.);
  }
  const double t = 999/500.;
  const std::array<double, 2> q{8.+.02*t, -334.+.02*t};
  rejects([&] {moving.update(t-.001, q, .02, .02, .2, .5);});
  rejects([&] {moving.update(t+.021, q, .02, .02, .2, .5);});
  rejects([&] {moving.update(t, {q[0]+bin,q[1]}, .02, .02, .2, .5);});
  rejects([&] {moving.update(t, q, .02, .02, .2, 1.51);});
  rejects([&] {moving.update(t, q, .02, .02, .2, -.01);});
  rejects([&] {moving.update(t, q, std::numeric_limits<double>::quiet_NaN(), .02, .2, .5);});
  assert(moving.update(t, q, .02, .02, .2, .5) == last);
  moving.reset();
  assert(moving.update(0., q, .02, .02, .2, .5) == 0.);
  // A new trial cannot inherit movement; a full stationary history stays off.
  for (int i = 1; i < 200; ++i) {assert(moving.update(i/500., q, .02, .02, .2, .5) == 0.);}
  std::cout << "Progress assistance history, symmetry, rest/opposed/reset and invalid-input checks passed\n";
}
