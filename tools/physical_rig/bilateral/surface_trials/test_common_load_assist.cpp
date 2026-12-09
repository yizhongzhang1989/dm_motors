#include "common_load_assist.hpp"
#include <cassert>
#include <limits>

int main()
{
  using surface_research::common_load_assist;
  for (double load : {-.64, -.1, 0., .1, .64}) {
    for (double gain : {0., .5, 1., 1.5}) {
      assert(common_load_assist(load, 0., .3, gain) == 0.);
      assert(common_load_assist(load, -.3, .3, gain) == 0.);
      assert(common_load_assist(load, .02, .3, gain) == 0.);
      assert(common_load_assist(load, .3, .02, gain) == 0.);
      for (double va : {.021, .04, .1, .5}) {
        for (double vb : {.021, .04, .1, .5}) {
          const double f = common_load_assist(load, va, vb, gain);
          assert(f >= 0. && f <= .06 && f <= gain * std::abs(load) + 1e-15);
          assert(f == common_load_assist(-load, vb, va, gain));
          assert(f == -common_load_assist(load, -va, -vb, gain));
          if (gain == 0. || load == 0.) {assert(f == 0.);}
          else {assert(f > 0.);}
        }
      }
    }
  }
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (int field = 0; field != 4; ++field) {
    double v[]{.1, .1, .1, 1.}; v[field] = nan; bool rejected = false;
    try {common_load_assist(v[0], v[1], v[2], v[3]);}
    catch (const std::invalid_argument &) {rejected = true;}
    assert(rejected);
  }
  for (double gain : {-.01, 1.501}) {
    bool rejected = false;
    try {common_load_assist(.1, .1, .1, gain);}
    catch (const std::invalid_argument &) {rejected = true;}
    assert(rejected);
  }
}
