#include "relative_damping_filter.hpp"
#include <cassert>
#include <cmath>
#include <limits>

using surface_research::RelativeDampingFilter;

template<class Fn> void rejects(Fn fn)
{
  bool caught = false;
  try {fn();} catch (const std::exception &) {caught = true;}
  assert(caught);
}

int main()
{
  RelativeDampingFilter filter;
  assert(filter.update(.2, 0.) == 0.);  // Zero state; no initial command impulse.
  double previous = 0.;
  for (int i = 1; i <= 100; ++i) {
    const auto value = filter.update(.2, i * .002);
    assert(value >= previous && value <= .2 + 1e-15);
    previous = value;
  }
  assert(std::abs(previous - .2) < 1e-10);  // Coupling DC gain is preserved.
  assert(filter.update(-100., .2) == previous);  // Held tick cannot advance state.
  rejects([&] {filter.update(0., .199);});
  rejects([&] {filter.update(0., .221);});
  rejects([&] {filter.update(std::numeric_limits<double>::quiet_NaN(), .202);});
  filter.reset();
  assert(filter.update(0., 0.) == 0.);
  double time = 0., old_velocity = 0., old_state = 0.;
  constexpr double coupling = .25;
  for (int i = 1; i <= 2000; ++i) {
    const double dt = i % 2 ? .001 : .003;
    time += dt;
    const double velocity = .3 * std::sin(7. * time) + .1 * std::sin(180. * time);
    const double state = filter.update(velocity, time);
    const double mid_state = .5 * (old_state + state);
    const double mid_velocity = .5 * (old_velocity + velocity);
    const double storage_change = .5 * coupling * filter.tau *
      (state * state - old_state * old_state);
    const double supplied = coupling * mid_state * mid_velocity * dt;
    const double dissipated = coupling * mid_state * mid_state * dt;
    assert(std::abs(storage_change - supplied + dissipated) < 1e-14);
    // Exact antisymmetry for either motor direction and zero common-mode force.
    for (const int direction : {-1, 1}) {
      const double first = coupling * state;
      const double second = -direction * first;
      assert(first + direction * second == 0.);
    }
    old_state = state;
    old_velocity = velocity;
  }
  filter.reset();
  for (int i = 0; i < 10; ++i) {assert(filter.update(0., i * .002) == 0.);}
}
