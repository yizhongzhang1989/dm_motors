#pragma once

#include "dm_motor_bilateral_control/bilateral.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace dm_motor_bilateral_control
{
// Research-only sampled virtual port. Not actual wire-hold/mechanical passivity.
enum class ContactSpringVariant {UnloadTracking, EnergyLimitedStiffness, EventUnloadGuard, MaxwellLead, ShelfMaxwell};

class ContactSpringResponse
{
public:
  ContactSpringResponse(ContactSpringVariant variant, double stiffness,
    double ratio, double transition_time, double fixed_spring_torque_cap)
  : variant_(variant), K_(stiffness), r_(ratio), tau_(transition_time),
    force_cap_(fixed_spring_torque_cap)
  {
    if ((variant_ != ContactSpringVariant::UnloadTracking &&
      variant_ != ContactSpringVariant::EnergyLimitedStiffness &&
      variant_ != ContactSpringVariant::EventUnloadGuard) ||
      !std::isfinite(K_) || K_ <= 0 || !std::isfinite(r_) || r_ <= 0 || r_ >= 1 ||
      !std::isfinite(tau_) || tau_ <= 0 || tau_ > .5 ||
      !std::isfinite(force_cap_) || force_cap_ <= 0)
    {throw std::invalid_argument("Invalid fixed contact spring domain");}
    budget_cap_ = force_cap_ * force_cap_ / (2 * K_);
    if (!std::isfinite(budget_cap_) || budget_cap_ <= 0)
    {throw std::invalid_argument("Invalid finite initial energy budget");}
    budget_ = budget_cap_;  // Explicit finite initial supply, not zero-energy startup.
    kappa_ = K_ * r_;
  }

  // Separate fixed domain: never reinterpret the legacy r<1 shelf as a lead.
  ContactSpringResponse(ContactSpringVariant variant, double maxwell_stiffness)
  : variant_(variant), K_(500.), r_(0.), tau_(.002), force_cap_(10.),
    maxwell_stiffness_(maxwell_stiffness)
  {
    if (variant_ != ContactSpringVariant::MaxwellLead ||
      (maxwell_stiffness_ != 500. && maxwell_stiffness_ != 1500.))
    {throw std::invalid_argument("Maxwell lead requires fixed K0=500, T=.002 and K1=500 or 1500");}
    // No energy tank is defined for this variant. Its zero ledger fields are
    // inactive, not a claim that the actual motor port needs no initial energy.
  }

  // One fixed parallel branch; the original shelf has its own unchanged state.
  explicit ContactSpringResponse(ContactSpringVariant variant)
  : variant_(variant), K_(500.), r_(.025), tau_(.5), force_cap_(10.),
    maxwell_stiffness_(60.)
  {
    if (variant_ != ContactSpringVariant::ShelfMaxwell)
    {throw std::invalid_argument("Fixed shelf-Maxwell constructor requires ShelfMaxwell");}
  }

  // Ordinary resets never refill the tank or erase an observed deficit.
  // A constructor is a separately declared episode and initial energy supply.
  void reset()
  {
    time_.reset(); previous_ = filtered_ = output_ = applied_force_ = potential_ = 0;
    kappa_ = K_ * r_; pending_ = false;
    unload_event_triggered_ = false;
    unload_event_before_ = unload_event_after_ = unload_event_force_jump_ = 0;
    maxwell_direct_force_ = maxwell_branch_force_ = 0;
    maxwell_scaled_direct_force_ = maxwell_scaled_branch_force_ = 0;
    shelf_force_ = shelf_scaled_force_ = maxwell_filtered_ = 0;
    if (variant_ == ContactSpringVariant::ShelfMaxwell) {kappa_ = 0;}
  }

  double update(double error, double acquisition_time, double maximum_gap)
  {
    if (failed_) {throw std::runtime_error("Contact spring failure is latched");}
    if (!std::isfinite(error) || !std::isfinite(acquisition_time) || acquisition_time < 0 ||
      !std::isfinite(maximum_gap) || maximum_gap <= 0)
    {throw std::invalid_argument("Invalid common-time contact observation");}
    const double dt = time_ ? acquisition_time - *time_ : 0;
    if (dt < 0 || dt > maximum_gap + 1e-12)
    {throw std::invalid_argument("Contact observation regressed or became stale");}
    if (time_ && dt == 0) {
      pending_ = true;  // A repeated common point makes no new energy/state advance.
      return output_;
    }
    if (pending_) {throw std::logic_error("Previous whole pair was not committed");}

    if (variant_ == ContactSpringVariant::ShelfMaxwell) {
      const double a = dt / (2 * tau_);
      const double z = time_ ?
        ((1-a)*filtered_ + a*(error+previous_))/(1+a) : error;
      // Match SpringResponse's first observation and later operation order.
      const double shelf = time_ ? r_*error+(1-r_)*z : error;
      const double am = dt / (2 * shelf_maxwell_tau_);
      const double x = time_ ?
        ((1-am)*maxwell_filtered_ + am*(error+previous_))/(1+am) : error;
      const double shelf_force = -K_*shelf;
      const double branch = -maxwell_stiffness_*(error-x);
      const double shaped = shelf+(maxwell_stiffness_/K_)*(error-x);
      const double total = -K_*shaped;
      if (!std::isfinite(z) || !std::isfinite(x) || !std::isfinite(shelf_force) ||
        !std::isfinite(branch) || !std::isfinite(shaped) || !std::isfinite(total))
      {throw std::runtime_error("Nonfinite shelf-Maxwell state or force");}
      filtered_ = z; maxwell_filtered_ = x; output_ = shaped;
      shelf_force_ = shelf_force; maxwell_branch_force_ = branch;
    } else if (variant_ == ContactSpringVariant::MaxwellLead) {
      const double a = dt / (2 * tau_);
      const double proposal = time_ ?
        ((1-a)*filtered_ + a*(error+previous_))/(1+a) : error;
      const double strain = error-proposal;
      const double direct = -K_*error;
      const double branch = -maxwell_stiffness_*strain;
      const double shaped = error+(maxwell_stiffness_/K_)*strain;
      const double total = -K_*shaped;
      if (!std::isfinite(proposal) || !std::isfinite(direct) ||
        !std::isfinite(branch) || !std::isfinite(shaped) || !std::isfinite(total))
      {throw std::runtime_error("Nonfinite Maxwell lead state or force");}
      filtered_ = proposal; output_ = shaped;
      maxwell_direct_force_ = direct; maxwell_branch_force_ = branch;
    } else if (variant_ != ContactSpringVariant::EnergyLimitedStiffness) {
      const double a = dt / (2 * tau_);
      const double proposal = time_ ?
        ((1-a)*filtered_ + a*(error+previous_))/(1+a) : error;
      if (variant_ == ContactSpringVariant::UnloadTracking) {
        filtered_ = std::clamp(proposal, std::min(0., error), std::max(0., error));
      } else {
        if (!std::isfinite(proposal))
        {throw std::runtime_error("Nonfinite event-unload proposal");}
        // Test the new Tustin proposal, not the previous state. No continuous
        // clipping: small same-sign excursions keep the original slow state.
        const bool opposite = error != 0 && proposal != 0 &&
          std::signbit(error) != std::signbit(proposal);
        const bool shrunken = error != 0 && proposal != 0 && !opposite &&
          std::abs(error) < .5*std::abs(proposal);
        const bool triggered = proposal != 0 && (error == 0 || opposite || shrunken);
        const double after = triggered ? error : proposal;
        const double force_jump = triggered ?
          -K_*(r_*error+(1-r_)*after) - (-K_*(r_*error+(1-r_)*proposal)) : 0;
        if (!std::isfinite(force_jump) || (triggered &&
          unload_event_count_ == std::numeric_limits<std::uint64_t>::max()))
        {throw std::runtime_error("Invalid event-unload diagnostic");}
        unload_event_triggered_ = triggered;
        unload_event_before_ = proposal; unload_event_after_ = after;
        unload_event_force_jump_ = force_jump;
        if (triggered) {++unload_event_count_;}
        filtered_ = after;
      }
      output_ = r_*error + (1-r_)*filtered_;
    } else {
      // The previous committed nominal spring force is paired with this observed
      // common-coordinate increment. This is a declared virtual-port surrogate;
      // it is NOT a reconstruction of actual per-axis CAN holds or motor torque.
      last_work_ = time_ ? applied_force_ * (error-previous_) : 0;
      const double available = budget_ - last_work_;
      if (!std::isfinite(available)) {throw std::runtime_error("Nonfinite virtual budget");}
      cumulative_work_ += last_work_;
      if (available < 0) {
        budget_ = available; failed_ = true;
        throw std::runtime_error("Observed virtual budget deficit; no debt erasure");
      }
      discarded_energy_ += std::max(0., available-budget_cap_);
      budget_ = std::min(available, budget_cap_);
      const double trial = time_ ? K_ + (kappa_-K_)*std::exp(-dt/tau_) : kappa_;
      const double error2 = error*error;
      if (!std::isfinite(error2)) {throw std::runtime_error("Contact storage overflow");}
      kappa_ = trial;
      if (error != 0) {
        kappa_ = std::min(kappa_, force_cap_/std::abs(error));
        kappa_ = std::min(kappa_, (2*budget_)/error2);
      }
      potential_ = .5*kappa_*error2;
      // Round only toward less stiffness if division/multiplication straddles
      // the exact storage boundary; never introduce a tolerance energy credit.
      for (int i = 0; potential_ > budget_ && i < 4; ++i) {
        kappa_ = std::nextafter(kappa_, 0.);
        potential_ = .5*kappa_*error2;
      }
      if (potential_ > budget_ || !std::isfinite(potential_))
      {failed_ = true; throw std::runtime_error("No finite feasible virtual storage");}
      limited_ = kappa_ < trial;
      filtered_ = 0;  // This variant has no filtered-error force state.
      output_ = (kappa_/K_)*error;
    }
    if (!std::isfinite(output_)) {throw std::runtime_error("Nonfinite contact spring");}
    previous_ = error; time_ = acquisition_time; pending_ = true;
    return output_;
  }

  std::array<dm_motor::Command, 2> reference(
    const std::array<dm_motor::Command, 2> & desired,
    const CommonTimePositions & positions, const Settings & settings)
  {
    if (settings.control_mode != ControlMode::DifferentialTorque ||
      settings.coupling_mode != CouplingMode::Bilateral || settings.stiffness != K_)
    {throw std::invalid_argument("Contact response requires the fixed bilateral differential spring");}
    const double raw = (positions.position[0]-desired[0].p) -
      settings.direction*(positions.position[1]-desired[1].p);
    const double change = update(raw, positions.time, settings.feedback_age)-raw;
    auto result = desired;
    result[0].p -= .5*change;
    result[1].p += .5*settings.direction*change;
    return result;
  }

  // Call once only after the complete pair passes the original output/codec
  // checks and is committed. Pass Output.coupling_scale, NOT gain_scale alone.
  // This accounts for protocol/recovery scaling of the nominal spring only.
  // It does not claim that encoded FF, asynchronous holds, or actual torque agree.
  void commit_scale(double scale)
  {
    if (failed_ || !pending_) {throw std::logic_error("No admissible pending contact pair");}
    if (!std::isfinite(scale) || scale < 0 || scale > 1)
    {throw std::invalid_argument("Invalid complete-pair coupling scale");}
    last_scale_ = scale;
    if (variant_ == ContactSpringVariant::EnergyLimitedStiffness) {
      kappa_ *= scale;
      // Use the identical storage grouping as update(). With nonnegative kappa
      // and scale <= 1 this cannot increase its already-feasible storage;
      // scale == 1 also leaves the accepted stiffness/force geometry untouched.
      const double error2 = previous_*previous_;
      potential_ = .5*kappa_*error2;
      if (!std::isfinite(potential_) || potential_ > budget_)
      {failed_ = true; throw std::runtime_error("Committed storage is infeasible");}
      output_ = (kappa_/K_)*previous_;
      applied_force_ = -K_*output_;
      limited_ = limited_ || scale < 1;
    } else {
      applied_force_ = -K_*output_*scale;
      if (variant_ == ContactSpringVariant::MaxwellLead) {
        // Nominal component bookkeeping only. Scaling does not back-calculate
        // the Maxwell state or certify passivity after output/codec limits.
        maxwell_scaled_direct_force_ = maxwell_direct_force_*scale;
        maxwell_scaled_branch_force_ = maxwell_branch_force_*scale;
      } else if (variant_ == ContactSpringVariant::ShelfMaxwell) {
        shelf_scaled_force_ = shelf_force_*scale;
        maxwell_scaled_branch_force_ = maxwell_branch_force_*scale;
      }
    }
    pending_ = false;
  }

  double input() const {return previous_;}
  double filtered() const {return filtered_;}
  double output() const {return output_;}
  std::optional<double> time() const {return time_;}
  bool has_filtered_error_state() const {return variant_ != ContactSpringVariant::EnergyLimitedStiffness;}
  bool has_shelf_maxwell_state() const {return variant_ == ContactSpringVariant::ShelfMaxwell;}
  bool has_maxwell_state() const {return variant_ == ContactSpringVariant::MaxwellLead || has_shelf_maxwell_state();}
  double maxwell_stiffness() const {return maxwell_stiffness_;}
  double maxwell_transition_time() const {return has_shelf_maxwell_state() ? shelf_maxwell_tau_ : has_maxwell_state() ? tau_ : 0.;}
  double maxwell_state() const {return has_shelf_maxwell_state() ? maxwell_filtered_ : has_maxwell_state() ? filtered_ : 0.;}
  double shelf_force() const {return shelf_force_;}
  double shelf_scaled_force() const {return shelf_scaled_force_;}
  double maxwell_direct_force() const {return maxwell_direct_force_;}
  double maxwell_branch_force() const {return maxwell_branch_force_;}
  double maxwell_scaled_direct_force() const {return maxwell_scaled_direct_force_;}
  double maxwell_scaled_branch_force() const {return maxwell_scaled_branch_force_;}
  // Diagnostics describe the last NEW common point, before core/codec scaling.
  // Duplicate time may resend the same flag, but never increments the count.
  // Count survives reset; it is not a count of physical motor applications.
  std::uint64_t unload_event_count() const {return unload_event_count_;}
  bool unload_event_triggered() const {return unload_event_triggered_;}
  double unload_event_before() const {return unload_event_before_;}
  double unload_event_after() const {return unload_event_after_;}
  double unload_event_force_jump() const {return unload_event_force_jump_;}
  double kappa() const {return kappa_;}
  double budget() const {return budget_;}
  double budget_cap() const {return budget_cap_;}
  double potential() const {return potential_;}
  double tank() const {return budget_-potential_;}
  double applied_nominal_spring_force() const {return applied_force_;}
  double last_virtual_work() const {return last_work_;}
  double cumulative_virtual_work() const {return cumulative_work_;}
  double discarded_energy() const {return discarded_energy_;}
  double last_scale() const {return last_scale_;}
  bool limited() const {return limited_;}
  bool failed() const {return failed_;}
  bool pending() const {return pending_;}

private:
  ContactSpringVariant variant_;
  double K_, r_, tau_, force_cap_, budget_cap_{0}, budget_{0}, kappa_{0};
  double previous_{0}, filtered_{0}, output_{0}, applied_force_{0}, potential_{0};
  double last_work_{0}, cumulative_work_{0}, discarded_energy_{0}, last_scale_{1};
  std::optional<double> time_;
  bool pending_{false}, limited_{false}, failed_{false};
  std::uint64_t unload_event_count_{0};
  bool unload_event_triggered_{false};
  double unload_event_before_{0}, unload_event_after_{0}, unload_event_force_jump_{0};
  double maxwell_stiffness_{0}, maxwell_direct_force_{0}, maxwell_branch_force_{0};
  double maxwell_scaled_direct_force_{0}, maxwell_scaled_branch_force_{0};
  static constexpr double shelf_maxwell_tau_ = .02;
  double shelf_force_{0}, shelf_scaled_force_{0}, maxwell_filtered_{0};
};
}  // namespace dm_motor_bilateral_control
