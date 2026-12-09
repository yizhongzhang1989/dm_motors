#pragma once
// Offline two-motor stepping. The constant link force is solved from the
// discrete potential difference, so a held spring force cannot create energy.
#include "coupling.hpp"
#include "coupling_extension_increment.hpp"
#include "dm_motor_control/simulation/device.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace surface_research {
struct CoupledStepResult {
  double force, force_residual, work_residual, dissipation;
  int iterations, accepted_steps, depth;
  double minimum_step;
};

inline CoupledStepResult coupled_step(
    std::array<dm_motor::simulation::VirtualMotor, 2>& motors,
    const three_motor_rig::Coupling& link, double now, double end, int depth = 0) {
  const double h = end - now;
  link.validate();
  if (!(h > 0 && h <= .001) || !std::isfinite(now) || !std::isfinite(end))
    throw std::invalid_argument("Finite coupled step in (0,1ms] required");
  for (const auto& motor : motors) {
    if (std::abs(motor.time() - now) > 1e-12 ||
        h > motor.parameters().integration_step + 1e-12)
      throw std::invalid_argument("Coupled step must be one aligned physical step");
    // Encoder subdivision would update the servo during the constant-force
    // solve. The onset model uses continuous sampling and no external anchor.
    if (motor.parameters().encoder_sample_period != 0 || motor.anchor().active)
      throw std::invalid_argument("Coupled onset step requires unanchored continuous encoder");
  }
  const double q0 = motors[0].state().position + motors[1].state().position;
  double force = link.evaluate(motors[0].state().position, motors[0].state().velocity,
                               motors[1].state().position, motors[1].state().velocity).torque1;
  for (int iteration = 1; iteration <= 16; ++iteration) {
    // Trial copies also copy actuator/filter history, RNG and device time.
    // Only the converged trial is committed; iterations do not advance I/O.
    auto trial = motors;
    for (auto& motor : trial) {
      motor.external_torque(force, 2 * h, now);
      motor.advance(end);
    }
    const double q1 = trial[0].state().position + trial[1].state().position;
    const double dq = q1 - q0;
    const auto increment = extension_increment(q0, q1, link.offset, link.half_gap);
    const double x0 = increment.x0, x1 = increment.x1, dx = increment.dx;
    // dx/dq is the fraction of this straight displacement outside the gap.
    // This form avoids subtraction of two almost equal potential energies.
    const double fraction = increment.fraction;
    const double required = -.5 * link.stiffness * (x0 + x1) * fraction - link.damping * dx / h;
    const double residual = force - required;
    if (std::abs(residual) <= 1e-10) {
      const double dissipation = link.damping * dx * dq / h;
      const double work_residual = force * dq + .5 * link.stiffness * dx * (x0 + x1) + dissipation;
      motors = std::move(trial);
      return {force, residual, work_residual, dissipation, iteration, 1, depth, h};
    }
    force = required;
  }
  // Static friction drops at breakaway. A single held-force trial can straddle
  // that discontinuity and have no fixed point. Resolve the event in time;
  // never commit an unconverged force or relax its work-balance tolerance.
  if (depth >= 20) throw std::runtime_error("Discrete coupling event failed to converge");
  const double middle = now + h / 2;
  const auto left = coupled_step(motors, link, now, middle, depth + 1);
  const auto right = coupled_step(motors, link, middle, end, depth + 1);
  return {(left.force + right.force) / 2,
          std::max(std::abs(left.force_residual), std::abs(right.force_residual)),
          std::max(std::abs(left.work_residual), std::abs(right.work_residual)),
          left.dissipation + right.dissipation, std::max(left.iterations, right.iterations),
          left.accepted_steps + right.accepted_steps, std::max(left.depth, right.depth),
          std::min(left.minimum_step, right.minimum_step)};
}
}  // namespace surface_research
