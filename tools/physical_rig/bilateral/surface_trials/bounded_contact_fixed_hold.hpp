#pragma once
#include "bounded_k200_contact.hpp"

namespace surface_research::bounded_contact_fixed_hold {
namespace base = surface_research::bounded_k200_contact;
constexpr double hold_start = 10.;

struct Governed {
  base::Result output;
  double requested;
  bool hold_active;
};

// External C fixture only. Copy this state before calculation and commit the
// copy only after publication succeeds. A deferred guard must not latch an
// unissued reference. The ordinary projection and independent guard still run.
struct Reference {
  bool latched = false;
  double position = 0.;
  double latched_elapsed = -1.;
  double last_plan_elapsed = -1.;

  Governed govern(double elapsed, bool active, double nominal, double measured,
                  double velocity, double age, double kp) {
    if (!std::isfinite(nominal) || nominal < -12.5 || nominal >= 12.5)
      throw std::runtime_error("Finite interior nominal reference required");
    const int declared_code = int(std::floor((nominal + 12.5) / base::bin));
    if (declared_code >= 65535 || std::abs(nominal-base::center(declared_code)) > 1e-10)
      throw std::runtime_error("Nominal reference requires an exact native midpoint");
    if (!std::isfinite(elapsed) || elapsed < 0. || elapsed >= 26.)
      throw std::runtime_error("Finite pre-endpoint source time required");
    if (!active) {
      if (elapsed != 0. || last_plan_elapsed >= 0. || latched)
        throw std::runtime_error("Probe/ARM cannot reset an active hold reference");
      return {base::govern(nominal, measured, velocity, age, kp), nominal, false};
    }
    if (elapsed < last_plan_elapsed)
      throw std::runtime_error("Hold reference source time moved backwards");
    // Latch the same projected position the previous source would issue at
    // the hold boundary. This introduces no extra inward step or load target.
    if (!latched && elapsed >= hold_start) {
      const auto first = base::govern(nominal, measured, velocity, age, kp);
      latched = true;
      position = first.position;
      latched_elapsed = elapsed;
      last_plan_elapsed = elapsed;
      return {first, position, position > nominal};
    }
    // Positive-face loading moves C toward smaller positions. Keep the fixed
    // reference until the nominal withdrawal catches it, then follow the
    // original plan. Dropping the latch at 15.5 s would reintroduce an inward
    // step because the nominal reference can still be deeper than the latch.
    const double requested = latched ? std::max(position, nominal) : nominal;
    auto output = base::govern(requested, measured, velocity, age, kp);
    output.limited = output.code != declared_code;
    last_plan_elapsed = elapsed;
    return {output, requested, requested > nominal};
  }
};
}
