#include "contact_spring_response.hpp"
#include "dm_motor_bilateral_control/spring_response.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace dm_motor_bilateral_control;
namespace {
int checks = 0;
void require(bool condition, const char * message)
{
  ++checks;
  if (!condition) {throw std::runtime_error(message);}
}
bool close(double a, double b)
{
  return std::abs(a-b) <= 64*std::numeric_limits<double>::epsilon()*
    std::max(1., std::max(std::abs(a), std::abs(b)));
}
template<class F> void rejects(F operation, const char * message)
{
  bool rejected = false;
  try {operation();} catch (const std::exception &) {rejected = true;}
  require(rejected, message);
}
ContactSpringResponse energy()
{
  return {ContactSpringVariant::EnergyLimitedStiffness, 500., .025, .5, 10.};
}
ContactSpringResponse event_guard()
{
  return {ContactSpringVariant::EventUnloadGuard, 500., .025, .5, 10.};
}
}

int main()
{
  try {
    // The clipping-only comparator removes stale force sign, not all active work.
    ContactSpringResponse unload(ContactSpringVariant::UnloadTracking, 500., .025, .5, 10.);
    const double errors[] = {.02, .01, 0., -.01, -.02};
    for (int i = 0; i < 5; ++i) {
      const double y = unload.update(errors[i], 1.+i*.002, .02);
      require(y*errors[i] >= 0 && std::abs(y) <= std::abs(errors[i]), "Unload sign/range");
      require(unload.filtered() >= std::min(0., errors[i]) &&
        unload.filtered() <= std::max(0., errors[i]), "Unload stored state range");
      unload.commit_scale(1.);
      if (errors[i] == 0) {require(y == 0, "Unload residual at zero error");}
    }

    // Small loading excursions must retain the actual original Tustin state,
    // unlike the every-observation clamp comparator.
    SpringResponse original(.025, .5);
    auto guard = event_guard();
    const double loading[] = {.1, .101, .099, .100, .098, .102};
    for (int i = 0; i < 6; ++i) {
      const double y = guard.update(loading[i], i*.002, .02);
      const double expected = original.update(loading[i], i*.002, .02);
      require(guard.filtered() == original.filtered() && close(y, expected) &&
        guard.unload_event_count() == 0 && !guard.unload_event_triggered(),
        "Event guard changed ordinary loading response");
      guard.commit_scale(1.);
    }
    require(guard.has_filtered_error_state(), "Event guard mislabeled as energy mode");

    // Fixed strict-half boundary: with dt=tau=.5, previous error/state .3125
    // and current error .125, the new proposal is exactly .25 in binary64.
    const double half_cases[] = {std::nextafter(.125, 0.), .125,
      std::nextafter(.125, 1.)};
    for (double error : half_cases) {
      auto edge = event_guard();
      edge.update(.3125, 0., 1.); edge.commit_scale(1.);
      edge.update(error, .5, 1.);
      require(edge.unload_event_triggered() == (error < .125),
        "Half-value trigger is not strict or tests the previous state");
      edge.commit_scale(1.);
    }

    auto event = event_guard();
    event.update(.1, 0., .02); event.commit_scale(1.);
    event.update(.04, .002, .02);
    require(event.unload_event_count() == 1 && event.unload_event_triggered() &&
      event.unload_event_before() > .08 && event.unload_event_after() == .04 &&
      event.filtered() == .04 && close(event.output(), .04), "Large shrink not reset to error");
    require(event.unload_event_force_jump() == -500.*event.output() -
      (-500.*(.025*.04+.975*event.unload_event_before())), "Nominal jump diagnostic mismatch");
    const double event_state = event.filtered();
    event.commit_scale(.5);
    require(event.filtered() == event_state &&
      event.applied_nominal_spring_force() == -500.*event.output()*.5,
      "Event commit changed slow state or misreported scaled nominal force");
    event.update(-.02, .004, .02);
    require(event.unload_event_count() == 2 && event.filtered() == -.02,
      "Sign crossing retained wrong-sign slow force");
    event.commit_scale(1.);
    event.update(0., .006, .02);
    require(event.unload_event_count() == 3 && event.filtered() == 0 && event.output() == 0,
      "Zero error retained slow state");
    event.commit_scale(1.);
    event.update(.1, .006, .02);
    require(event.unload_event_count() == 3 && event.input() == 0 && event.output() == 0,
      "Duplicate time advanced event state");
    event.commit_scale(1.);
    event.update(0., .008, .02);
    require(event.unload_event_count() == 3 && !event.unload_event_triggered() &&
      event.unload_event_force_jump() == 0, "Zero proposal spuriously triggers");
    event.commit_scale(1.);
    event.reset();
    require(event.unload_event_count() == 3 && !event.unload_event_triggered() &&
      event.unload_event_before() == 0 && event.unload_event_after() == 0 && !event.time(),
      "Reset erased event count or retained stale event diagnostics");
    auto overflow = event_guard();
    overflow.update(std::numeric_limits<double>::max()/1024., 0., 1.);
    overflow.commit_scale(1.);
    rejects([&] {overflow.update(std::numeric_limits<double>::max(), .5, 1.);},
      "Nonfinite Tustin proposal accepted by sign comparison");

    auto c = energy();
    require(c.budget() == c.budget_cap() && c.budget() > 0, "Initial supply declared");
    c.update(.01, 1., .02);
    const double initial_budget = c.budget();
    const double before_k = c.kappa();
    const double before_v = c.potential();
    require(c.tank() >= 0 && c.pending(), "First feasible pending state");
    rejects([&] {c.update(.01, 1.002, .02);}, "Uncommitted pair accepted");
    c.commit_scale(.5);
    require(close(c.kappa(), .5*before_k) && close(c.potential(), .5*before_v), "Protocol scale not reflected in state");
    require(c.budget() == initial_budget && c.tank() >= 0, "Scaling invented total energy");
    const double held_force = c.applied_nominal_spring_force();
    require(close(held_force, -c.kappa()*.01), "Committed virtual effort mismatch");
    rejects([&] {c.commit_scale(1.);}, "Double commit accepted");
    const double preserved_k = c.kappa(), preserved_b = c.budget();
    const double duplicate = c.update(.01, 1., .02);
    require(c.kappa() == preserved_k && c.budget() == preserved_b, "Duplicate advances state");
    require(close(duplicate, preserved_k*.01/500.), "Duplicate output changed");
    c.commit_scale(1.);

    c.update(.02, 1.002, .02);
    const double independently_accounted_work = held_force*(.02-.01);
    require(close(c.last_virtual_work(), independently_accounted_work), "Wrong committed-force work pairing");
    require(close(c.budget()+c.discarded_energy(), preserved_b-independently_accounted_work), "Budget/discard conservation");
    require(c.potential() <= c.budget() && c.tank() >= 0, "Unfunded stiffness");
    c.commit_scale(1.);
    const auto old_time = c.time();
    const double old_budget = c.budget(), old_output = c.output();
    rejects([&] {c.update(.02, .9, .02);}, "Old clock accepted");
    rejects([&] {c.update(.02, 1.1, .02);}, "Stale clock accepted");
    require(c.time() == old_time && c.budget() == old_budget && c.output() == old_output,
      "Rejected clock mutated committed state");
    c.update(0., 1.004, .02);
    require(c.output() == 0 && c.potential() == 0, "Energy candidate retains zero-cross force");
    c.commit_scale(1.);
    const double after_work_budget = c.budget();
    c.reset();
    require(c.budget() == after_work_budget && !c.time() && !c.pending(), "Reset replenished budget");

    auto limited = energy();
    limited.update(1., 0., .02);
    require(limited.limited() && limited.kappa() < 500. && limited.potential() <= limited.budget(),
      "Finite budget hides static stiffness loss");
    limited.commit_scale(0.);
    require(limited.kappa() == 0 && limited.output() == 0 && limited.potential() == 0,
      "Zero coupling commit leaves hidden spring");

    // Fixed arithmetic boundary cases, not a controller-parameter search.
    // All initial errors below activate the same 0.1 J storage cap. Include
    // both signs and the adjacent binary64 values; use strict inequalities.
    const double scales[] = {1., std::nextafter(1., 0.), .5,
      std::numeric_limits<double>::denorm_min(), 0.};
    int regrouping_witnesses = 0;
    for (int n = 257; n <= 512; ++n) {
      const double center = n/1024.;
      const double magnitudes[] = {std::nextafter(center, 0.), center,
        std::nextafter(center, std::numeric_limits<double>::infinity())};
      for (double magnitude : magnitudes) {
        for (double sign : {-1., 1.}) {
          for (double scale : scales) {
            auto boundary = energy();
            const double error = sign*magnitude;
            boundary.update(error, 0., .02);
            const double k = boundary.kappa(), v = boundary.potential();
            const double b = boundary.budget(), y = boundary.output();
            require(v <= b && boundary.tank() >= 0, "Boundary update infeasible");
            // Detect the actual former association defect without relying on
            // an inferred error from a rejected model pair.
            if (scale == 1. && ((.5*k)*error)*error > b) {++regrouping_witnesses;}
            boundary.commit_scale(scale);
            require(boundary.kappa() == k*scale && boundary.budget() == b,
              "Commit changed admitted stiffness or total budget");
            require(boundary.potential() <= v && boundary.potential() <= b &&
              boundary.tank() >= 0 && !boundary.failed() && !boundary.pending(),
              "Scaled boundary storage infeasible");
            require(boundary.output() == (boundary.kappa()/500.)*error &&
              boundary.applied_nominal_spring_force() == -500.*boundary.output(),
              "Scaled geometry/nominal effort disagree");
            if (scale == 1.) {
              require(boundary.kappa() == k && boundary.potential() == v &&
                boundary.output() == y, "Unit commit changed accepted boundary state");
            }
          }
        }
      }
    }
    require(regrouping_witnesses > 0, "Boundary cases missed former regrouping defect");

    auto debt = energy();
    debt.update(.02, 0., .02); debt.commit_scale(1.);
    rejects([&] {debt.update(-10., .002, .02);}, "Unfunded previous work accepted");
    require(debt.failed() && debt.budget() < 0, "Deficit erased");
    const double negative_budget = debt.budget();
    debt.reset();
    require(debt.failed() && debt.budget() == negative_budget, "Reset erased latched debt");
    rejects([&] {debt.update(0., 1., .02);}, "Failed episode restarted itself");

    // Geometry bridge: same original subtraction and unchanged non-position tuple.
    auto bridge = energy();
    Settings settings;
    settings.control_mode = ControlMode::DifferentialTorque;
    settings.coupling_mode = CouplingMode::Bilateral;
    settings.stiffness = 500.; settings.direction = 1;
    std::array<dm_motor::Command, 2> desired{{{0., .1, 0., 1.305, .02}, {0., .1, 0., 1.305, -.02}}};
    CommonTimePositions positions;
    positions.time = 0.; positions.position = {.01, -.01};
    const auto shaped = bridge.reference(desired, positions, settings);
    require(close((positions.position[0]-shaped[0].p)-(positions.position[1]-shaped[1].p),
      bridge.output()), "Geometry bridge error");
    for (int i = 0; i < 2; ++i) {
      require(shaped[i].v == desired[i].v && shaped[i].kp == desired[i].kp &&
        shaped[i].kd == desired[i].kd && shaped[i].t == desired[i].t, "Bridge changed non-position tuple");
    }
    bridge.commit_scale(1.);
    auto guarded_bridge = event_guard();
    guarded_bridge.reference(desired, positions, settings);
    guarded_bridge.commit_scale(1.);
    positions.time = .002; positions.position = {-.01, .01};
    const auto guarded_shaped = guarded_bridge.reference(desired, positions, settings);
    require(guarded_bridge.unload_event_triggered() &&
      close((positions.position[0]-guarded_shaped[0].p)-
      (positions.position[1]-guarded_shaped[1].p), guarded_bridge.output()),
      "Event geometry bridge error");
    for (int i = 0; i < 2; ++i) {
      require(guarded_shaped[i].v == desired[i].v && guarded_shaped[i].kp == desired[i].kp &&
        guarded_shaped[i].kd == desired[i].kd && guarded_shaped[i].t == desired[i].t,
        "Event bridge changed non-position tuple");
    }
    guarded_bridge.commit_scale(.5);
    rejects([] {ContactSpringResponse bad(ContactSpringVariant::EnergyLimitedStiffness,500.,1.,.5,10.);},
      "Invalid ratio accepted");
    std::cout << "{\"completed\":true,\"checks\":" << checks
              << ",\"scope\":\"bounded virtual-state/commit checks only; no motor passivity or performance claim\"}\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "check " << checks << ": " << error.what() << '\n';
    return 1;
  }
}
