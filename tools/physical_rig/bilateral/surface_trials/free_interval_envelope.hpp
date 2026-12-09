#pragma once
#include "dm_motor_bilateral_control/bilateral.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace surface_research {
struct FreeIntervalEnvelopeProfile {
  bool enabled, tunable, extra_b_damping, leader_velocity, rest_unloading;
  bool master_zero_effort, slave_effort_budget, net_unloading;
  double gain, master_residual_damping;
};
inline void validate_free_interval_envelope(bool selected, const FreeIntervalEnvelopeProfile& p) {
  if (!selected) return;
  if (!(p.enabled && p.tunable && p.extra_b_damping && p.leader_velocity &&
        p.rest_unloading && p.master_zero_effort && p.slave_effort_budget &&
        p.net_unloading && p.gain == 40. && p.master_residual_damping == .1))
    throw std::invalid_argument("Interval envelope requires complete free40/rest/master-residual/B-budget profile");
}

// Opt-in research command shaping, after the original same-feedback budget.
// At weight==0 only: a coded host-estimate envelope over raw |vB|<=.5.
// This changes dynamic native damping, including at rest; it does not prove
// physical force, device application time, stability or normal release.
inline bool project_free_interval_envelope(
    dm_motor_bilateral_control::Output& output, double weight,
    const std::array<dm_motor_bilateral_control::Sample,2>& latest,
    const std::array<dm_motor_bilateral_control::AxisLimits,2>& limits) {
  if (!std::isfinite(weight) || weight<0. || weight>1.)
    throw std::invalid_argument("Invalid interval-envelope contact weight");
  if (weight==1.) return false; // Exact full-contact command and old guard.
  auto& target=output.targets[1];const auto& axis=limits[1];axis.validate();
  const double vb=axis.direction*latest[1].velocity;
  if (target.kp!=0. || !std::isfinite(vb) || std::abs(vb)>.5 ||
      axis.mapping.v!=50. || axis.mapping.t!=10.)
    throw std::invalid_argument("Interval envelope requires current P0/v50/t10/.5-speed profile");
  auto encode=[&](double kd,double ff) {
    const dm_motor::Command native{axis.direction*(target.p-axis.offset),
      axis.direction*target.v,target.kp,kd,axis.direction*ff};
    dm_motor::validate_command(native,axis.mapping,axis.command);
    return dm_motor::decode_mit(dm_motor::mit_frame(2,native,axis.mapping),axis.mapping);
  };
  const auto original=encode(target.kd,target.t);
  constexpr double ff_step=20./4095., d_step=5./4095., V=.5;
  const double effort=original.kd*(original.v-vb)+original.t;
  const double inner=.64+.16*weight-ff_step, H=.8-2.*ff_step;
  if (!std::isfinite(effort) || std::abs(effort)>inner+1e-10)
    throw std::runtime_error("Original same-feedback B budget missing");
  if (std::abs(original.kd*original.v+original.t)+V*original.kd<=H) return false;
  const int old_code=static_cast<int>(std::llround(original.kd/d_step));
  double bound=original.kd;
  for (int sign:{-1,1}) {
    const double numerator=H-sign*effort,denominator=V+sign*vb;
    if (denominator>0.) bound=std::min(bound,std::max(0.,numerator/denominator));
    else if (numerator<0.) bound=0.;
  }
  const int free_code=std::clamp(static_cast<int>(std::floor(bound/d_step)),0,old_code);
  const int code=std::clamp(static_cast<int>(std::floor(weight*old_code+(1.-weight)*free_code)),0,old_code);
  if (code==old_code) return false;
  // Interior requests survive the driver's floor codec without boundary aliasing.
  const double kd_request=(code+.5)*d_step;
  const double kd=encode(kd_request,target.t).kd;
  const double ideal=effort-kd*(original.v-vb);
  const int lower=static_cast<int>(std::floor((ideal+10.)/ff_step));
  double best_error=std::numeric_limits<double>::infinity(),best_ff=0.,best_effort=0.;
  for (int ff_code:{lower,lower+1}) {
    if (ff_code<0 || ff_code>4095) continue;
    const double request=axis.direction*((ff_code+.5)*ff_step-10.);
    const auto decoded=encode(kd_request,request);
    if (static_cast<int>(std::llround(decoded.kd/d_step))!=code)
      throw std::runtime_error("Interval damping code roundtrip failed");
    const double after=decoded.kd*(decoded.v-vb)+decoded.t;
    const double envelope=std::abs(decoded.kd*decoded.v+decoded.t)+V*decoded.kd;
    const double error=std::abs(after-effort);
    if (std::abs(after)>inner+1e-12 || (weight==0. && envelope>.8-ff_step+1e-12)) continue;
    if (error<best_error) {best_error=error;best_ff=request;best_effort=after;}
  }
  if (!std::isfinite(best_error) || best_error>ff_step+1e-12)
    throw std::runtime_error("No coded B interval-envelope command");
  target.kd=kd_request;target.t=best_ff;
  output.estimated_torque[1]=axis.direction*best_effort;
  return true;
}
} // namespace surface_research
