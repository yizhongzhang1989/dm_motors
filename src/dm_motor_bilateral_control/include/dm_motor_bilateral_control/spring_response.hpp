#pragma once

#include "dm_motor_bilateral_control/bilateral.hpp"
#include <cmath>
#include <optional>
#include <stdexcept>

namespace dm_motor_bilateral_control
{
// Unity DC spring response H(s)=r+(1-r)/(1+tau*s). This changes dynamic
// impedance, not the configured static stiffness. Report r and tau explicitly.
// State advances on common acquisition time, never timer time or plant truth.
class SpringResponse
{
public:
  SpringResponse(double high_frequency_ratio, double transition_time,
    double parallel_stiffness = 0., double parallel_transition_time = .02)
  : ratio_(high_frequency_ratio), tau_(transition_time),
    parallel_stiffness_(parallel_stiffness), parallel_tau_(parallel_transition_time)
  {
    if (!std::isfinite(ratio_) || ratio_ <= 0 || ratio_ > 1 ||
      !std::isfinite(tau_) || tau_ <= 0 || tau_ > .5)
    {throw std::invalid_argument("Spring response requires ratio in (0,1] and time in (0,0.5] seconds");}
    // Keep the original profiles and admit only the selected additional T=.04.
    if (!std::isfinite(parallel_stiffness_) ||
      (parallel_stiffness_ != 0. && parallel_stiffness_ != 60.) ||
      (parallel_tau_ != .02 && !(parallel_stiffness_ == 60. && parallel_tau_ == .04)))
    {throw std::invalid_argument("Parallel Maxwell requires 0/.02, 60/.02 or 60/.04");}
    if (parallel_enabled() && (ratio_ != .025 || tau_ != .5))
    {throw std::invalid_argument("Enabled parallel Maxwell requires the selected r.025/tau.5 shelf");}
  }

  bool enabled() const {return ratio_ < 1 || parallel_enabled();}
  bool parallel_enabled() const {return parallel_stiffness_ != 0.;}
  double parallel_stiffness() const {return parallel_stiffness_;}
  double parallel_transition_time() const {return parallel_tau_;}
  double parallel_state() const {return parallel_filtered_;}
  double shelf_force() const {return shelf_force_;}
  double parallel_force() const {return parallel_force_;}
  double scaled_shelf_force() const {return scaled_shelf_force_;}
  double scaled_parallel_force() const {return scaled_parallel_force_;}
  double nominal_force() const {return nominal_force_;}
  double last_scale() const {return last_scale_;}
  bool pending() const {return pending_;}
  void validate_stiffness(double stiffness) const
  {
    if (parallel_enabled() && (!std::isfinite(stiffness) || stiffness != 500.))
    {throw std::invalid_argument("Enabled parallel Maxwell requires selected finite K500");}
  }
  void validate_configuration(const Settings & settings, bool common_velocity_response_enabled = false) const
  {
    if (!parallel_enabled()) {return;}
    validate_stiffness(settings.stiffness);
    if (settings.control_mode != ControlMode::DifferentialTorque ||
      settings.coupling_mode != CouplingMode::Bilateral || common_velocity_response_enabled)
    {throw std::invalid_argument("Selected parallel Maxwell requires bilateral differential torque and unchanged common velocity");}
  }
  double ratio() const {return ratio_;}
  double transition_time() const {return tau_;}
  double input() const {return previous_;}
  double filtered() const {return filtered_;}
  double output() const {return output_;}
  std::optional<double> time() const {return time_;}
  void reset()
  {
    time_.reset(); previous_ = filtered_ = output_ = 0;
    parallel_filtered_ = shelf_force_ = parallel_force_ = 0;
    scaled_shelf_force_ = scaled_parallel_force_ = nominal_force_ = 0;
    last_scale_ = 0;
    pending_ = false;
  }

  double update(double error, double acquisition_time, double maximum_gap)
  {
    if (parallel_enabled())
    {throw std::logic_error("Parallel Maxwell update requires the nominal stiffness argument");}
    if (!std::isfinite(error) || !std::isfinite(acquisition_time) || acquisition_time < 0 ||
      !std::isfinite(maximum_gap) || maximum_gap <= 0)
    {throw std::invalid_argument("Invalid spring response observation");}
    if (!time_) {
      time_ = acquisition_time; previous_ = filtered_ = output_ = error;
      return output_;
    }
    const double dt = acquisition_time - *time_;
    if (dt < 0 || dt > maximum_gap + 1e-12) {
      throw std::invalid_argument("Spring response observation regressed or became stale");
    }
    if (dt == 0) {return output_;}
    const double a = dt / (2 * tau_);
    filtered_ = ((1 - a) * filtered_ + a * (error + previous_)) / (1 + a);
    output_ = ratio_ * error + (1 - ratio_) * filtered_;
    if (!std::isfinite(output_)) {throw std::runtime_error("Nonfinite spring response state");}
    previous_ = error; time_ = acquisition_time;
    return output_;
  }

  double update(double error, double acquisition_time, double maximum_gap, double stiffness)
  {
    // The disabled path executes the original update, with its original order.
    if (!parallel_enabled()) {return update(error, acquisition_time, maximum_gap);}
    validate_stiffness(stiffness);
    if (!std::isfinite(error) || !std::isfinite(acquisition_time) || acquisition_time < 0 ||
      !std::isfinite(maximum_gap) || maximum_gap <= 0)
    {throw std::invalid_argument("Invalid parallel spring observation");}
    const double dt = time_ ? acquisition_time-*time_ : 0;
    if (dt < 0 || dt > maximum_gap+1e-12)
    {throw std::invalid_argument("Parallel spring observation regressed or became stale");}
    if (time_ && dt == 0) {pending_ = true; return output_;}
    if (pending_) {throw std::logic_error("Previous nominal spring pair was not validated");}
    // Same initialization and arithmetic as the frozen shelf_maxwell candidate.
    const double a = dt/(2*tau_);
    const double z = time_ ? ((1-a)*filtered_+a*(error+previous_))/(1+a) : error;
    const double shelf = time_ ? ratio_*error+(1-ratio_)*z : error;
    const double am = dt/(2*parallel_tau_);
    const double x = time_ ?
      ((1-am)*parallel_filtered_+am*(error+previous_))/(1+am) : error;
    const double shelf_force = -stiffness*shelf;
    const double branch = -parallel_stiffness_*(error-x);
    const double shaped = shelf+(parallel_stiffness_/stiffness)*(error-x);
    const double total = -stiffness*shaped;
    if (!std::isfinite(z) || !std::isfinite(x) || !std::isfinite(shelf_force) ||
      !std::isfinite(branch) || !std::isfinite(shaped) || !std::isfinite(total))
    {throw std::runtime_error("Nonfinite parallel spring state or force");}
    filtered_ = z; parallel_filtered_ = x; output_ = shaped;
    shelf_force_ = shelf_force; parallel_force_ = branch;
    previous_ = error; time_ = acquisition_time; pending_ = true;
    return output_;
  }

  // Nominal, complete-pair codec validation only; not DDS/CAN/device application.
  // Scaling never changes either filter state or supplies a passivity guarantee.
  void commit_scale(double scale)
  {
    if (!parallel_enabled()) {return;}
    if (!pending_) {throw std::logic_error("No pending parallel spring pair");}
    if (!std::isfinite(scale) || scale < 0 || scale > 1)
    {throw std::invalid_argument("Invalid nominal spring pair scale");}
    last_scale_ = scale;
    nominal_force_ = -500.*output_*scale;
    scaled_shelf_force_ = shelf_force_*scale;
    scaled_parallel_force_ = parallel_force_*scale;
    pending_ = false;
  }

  std::array<dm_motor::Command, 2> reference(
    const std::array<dm_motor::Command, 2> & desired,
    const CommonTimePositions & positions, const Settings & settings)
  {
    if (!enabled()) {return desired;}
    if (settings.control_mode != ControlMode::DifferentialTorque ||
      settings.coupling_mode != CouplingMode::Bilateral)
    {throw std::invalid_argument("Spring response requires bilateral differential torque mode");}
    const double raw = (positions.position[0] - desired[0].p) -
      settings.direction * (positions.position[1] - desired[1].p);
    const double change = (parallel_enabled() ?
      update(raw, positions.time, settings.feedback_age, settings.stiffness) :
      update(raw, positions.time, settings.feedback_age)) - raw;
    auto result = desired;
    // Only the unused native position reference changes. Measured positions,
    // timestamps, velocity references, damping and friction remain intact.
    result[0].p -= .5 * change;
    result[1].p += .5 * settings.direction * change;
    return result;
  }

private:
  double ratio_, tau_;
  std::optional<double> time_;
  double previous_{0}, filtered_{0}, output_{0};
  double parallel_stiffness_{0}, parallel_tau_{.02}, parallel_filtered_{0};
  double shelf_force_{0}, parallel_force_{0}, scaled_shelf_force_{0}, scaled_parallel_force_{0};
  double nominal_force_{0}, last_scale_{0};
  bool pending_{false};
};
}  // namespace dm_motor_bilateral_control
