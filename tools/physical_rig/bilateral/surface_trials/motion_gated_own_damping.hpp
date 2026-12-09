#pragma once
#include "position_increment_velocity_reference32.hpp"
#include "dm_motor_bilateral_control/free_slave_effort_budget.hpp"
#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Experimental B-only damping transfer. No trajectory clock or learned bias.
// The enclosing complete-pair proposal owns the transaction and commits last.
class MotionGatedOwnDamping {
 public:
  static constexpr double window = .100, motion = 2.*25./65535.;
  static constexpr double transfer_limit = .4;
  struct Step {
    double displacement{}, own_velocity{}, transferred{}, before{}, after{};
    bool motion_proven{}, active{}, budgeted{};
  };
  void update(double time, double qa, double qb) {
    auto next = *this;
    next.advance(time, qa, qb);
    *this = next;
  }
  void apply(dm_motor_bilateral_control::Output &output, double weight,
      double rest, double recovery,
      const std::array<dm_motor_bilateral_control::Sample,2> &latest,
      const std::array<dm_motor_bilateral_control::AxisLimits,2> &limits) {
    if (!std::isfinite(weight) || weight<0 || weight>1 ||
        !std::isfinite(rest) || rest<0 || rest>1 ||
        !std::isfinite(recovery) || recovery<0 || recovery>1)
      throw std::invalid_argument("Invalid own-damping gate/scale");
    step_.active=false;step_.transferred=0.;step_.budgeted=false;
    if (weight!=0. || !step_.motion_proven || rest==0. || recovery==0.) return;
    auto proposed=output;
    auto &target=proposed.targets[1];const auto &axis=limits[1];axis.validate();
    if (target.kp!=0. || !std::isfinite(latest[1].velocity))
      throw std::invalid_argument("Own damping requires finite P0 feedback");
    auto decode=[&](const dm_motor::Command &t) {
      const dm_motor::Command native{axis.direction*(t.p-axis.offset),
        axis.direction*t.v,t.kp,t.kd,axis.direction*t.t};
      dm_motor::validate_command(native,axis.mapping,axis.command);
      return dm_motor::decode_mit(dm_motor::mit_frame(2,native,axis.mapping),axis.mapping);
    };
    const auto old=decode(target);
    const double kd_step=5./4095., torque_step=2.*axis.mapping.t/4095.;
    const int old_code=static_cast<int>(std::llround(old.kd/kd_step));
    const int codes=std::min(old_code,static_cast<int>(std::floor(
        transfer_limit*rest*recovery/kd_step)));
    if (codes<=0) return;
    const int new_code=old_code-codes;
    target.kd=(new_code+.5)*kd_step;
    const auto reduced=decode(target);
    const double delta=old.kd-reduced.kd;
    if (!(delta>0. && delta<=transfer_limit+1e-12 && reduced.kd>=0.))
      throw std::runtime_error("Encoded own-damping transfer outside bound");
    // Keep the original encoded leader-velocity torque. Replace only this
    // share of native own-velocity feedback with the B-position secant.
    const double wanted=old.t+delta*(old.v-axis.direction*step_.own_velocity);
    const double code=std::floor((wanted+axis.mapping.t)/torque_step+.5);
    if (!std::isfinite(code) || code<0. || code>=4095.)
      throw std::runtime_error("Own-damping feedforward not representable");
    target.t=axis.direction*((code+.5)*torque_step-axis.mapping.t);
    const auto encoded=decode(target);
    const double before=axis.direction*(encoded.kd*(encoded.v-
      axis.direction*latest[1].velocity)+encoded.t);
    proposed.estimated_torque[1]=before;
    const bool budgeted=budget_free_slave_effort(proposed,weight,latest,limits);
    for (double effort:proposed.estimated_torque)
      if (!std::isfinite(effort) || std::abs(effort)>.8)
        throw std::runtime_error("Own-damping complete pair exceeds native admission");
    if (std::abs(proposed.estimated_torque[1])+torque_step>.64+1e-12)
      throw std::runtime_error("Own-damping free budget violated");
    // Nominal spring/raw component fields retain their original meaning.
    // The final target and estimate include the transfer and its budget.
    proposed.decoded_kd=encoded.kd;
    output=proposed;
    step_.active=true;step_.transferred=delta;step_.budgeted=budgeted;
    step_.before=before;step_.after=proposed.estimated_torque[1];
  }
  const Step &step() const { return step_; }
  double time() const { return time_; }
  void reset() { *this=MotionGatedOwnDamping{}; }
 private:
  struct Point { double time{},position{}; };
  static constexpr std::size_t capacity=512;
  std::array<Point,capacity> points_{};
  std::size_t head_{},count_{};
  double time_{},qa_{},qb_{};
  PositionIncrementVelocityReference32 own_{};
  Step step_{};
  void advance(double time,double qa,double qb) {
    if (!std::isfinite(time) || time<0 || !std::isfinite(qa) || !std::isfinite(qb))
      throw std::invalid_argument("Nonfinite own-damping observation");
    if (count_ && time==time_) {
      if (qa!=qa_ || qb!=qb_) throw std::invalid_argument("Changed duplicate own-damping sample");
      return;
    }
    if (count_ && (time<time_ || time-time_>.020+1e-12))
      throw std::invalid_argument("Discontinuous own-damping clock");
    const double v=own_.update(qb,time),cutoff=time-window;
    while (count_>1 && points_[(head_+1)%capacity].time<=cutoff) {
      head_=(head_+1)%capacity;--count_;
    }
    if (count_>=capacity) throw std::invalid_argument("Own-damping history exhausted");
    points_[(head_+count_)%capacity]={time,qa};++count_;
    step_={};step_.own_velocity=v;
    if (count_>=2 && points_[head_].time<=cutoff) {
      const auto a=points_[head_],b=points_[(head_+1)%capacity];
      const double fraction=(cutoff-a.time)/(b.time-a.time);
      if (!(fraction>=0 && fraction<=1)) throw std::runtime_error("Missing motion bracket");
      step_.displacement=qa-(a.position+fraction*(b.position-a.position));
      step_.motion_proven=std::abs(step_.displacement)+1e-12>=motion;
    }
    time_=time;qa_=qa;qb_=qb;
  }
};
} // namespace surface_research
