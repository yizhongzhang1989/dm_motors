#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>
#include <utility>

namespace surface_research {
struct FreeFrictionStep {
  double delayed_velocity{},delayed_torque{},matched_velocity{},matched_torque{};
  double q_velocity{},q_torque{},raw_estimate{},bounded_estimate{},filtered_estimate{};
};

// Offline known-free B observer. Inputs are received, bin-centered motor torque
// and velocity, never simulator truth. Assumes the saved B inertia/reporting
// priors and no external load in the declared free region; not calibrated
// friction, unknown-contact compensation, or a passivity guarantee.
class FreeFrictionObserver {
 public:
  static constexpr double inertia=.0034545330159885504;
  static constexpr double velocity_tau=.0014899380360790095;
  static constexpr double velocity_delay=.001013687421799013;
  static constexpr double torque_tau=.012,torque_delay=.002;
  static constexpr double observer_tau=.020,output_tau=.030,cap=.3,max_gap=.020;

  FreeFrictionStep update(double time,double velocity,double torque,bool known_free) {
    if(!std::isfinite(time)||time<0||!std::isfinite(velocity)||std::abs(velocity)>50||
       !std::isfinite(torque)||std::abs(torque)>10)
      throw std::invalid_argument("Invalid received friction-observer sample");
    if(seen_) {
      const double dt=time-time_;
      if(dt<0||dt>max_gap+1e-12||
         (dt==0&&(velocity!=input_v_||torque!=input_t_||known_free!=permission_)))
        throw std::invalid_argument("Discontinuous friction-observer receive clock");
      if(dt==0)return last_;
    }
    auto next=*this;
    const auto result=next.advance(time,velocity,torque,known_free);
    for(double value:{result.delayed_velocity,result.delayed_torque,result.matched_velocity,
        result.matched_torque,result.q_velocity,result.q_torque,result.raw_estimate,
        result.bounded_estimate,result.filtered_estimate})
      if(!std::isfinite(value))throw std::invalid_argument("Friction observer overflow");
    *this=std::move(next);return result;
  }
  void reset(){*this=FreeFrictionObserver();}
  double time()const{return time_;}
  double estimate()const{return filtered_;}

 private:
  struct Packet {double time,velocity,torque;};
  std::deque<Packet> history_;
  bool seen_{},permission_{};
  double time_{},input_v_{},input_t_{},matched_v_{},matched_t_{},qv_{},qt_{},filtered_{};
  FreeFrictionStep last_{};

  double delayed(double time,bool velocity)const {
    // Explicit zero initial estimator history; not fictional sensor evidence.
    if(history_.empty()||time<history_.front().time)return 0.;
    const auto upper=std::lower_bound(history_.begin(),history_.end(),time,
      [](const Packet& p,double t){return p.time<t;});
    if(upper==history_.end())throw std::invalid_argument("Future delayed-observer access");
    const auto value=[&](const Packet& p){return velocity?p.velocity:p.torque;};
    if(upper->time==time||upper==history_.begin())return value(*upper);
    const auto lower=std::prev(upper);
    const double fraction=(time-lower->time)/(upper->time-lower->time);
    return value(*lower)+fraction*(value(*upper)-value(*lower));
  }

  FreeFrictionStep advance(double time,double velocity,double torque,bool free) {
    const double dt=seen_?time-time_:0.;FreeFrictionStep result;
    if(!free) {
      // Do not identify environmental forces. Keep only a decaying output
      // state; caller additionally multiplies by the original geometry blend.
      history_.clear();matched_v_=matched_t_=qv_=qt_=0.;
    } else {
      history_.push_back({time,velocity,torque});
      while(history_.size()>2&&history_[1].time<time-.025)history_.pop_front();
      if(history_.size()>1024)throw std::invalid_argument("Observer history bound exceeded");
      result.delayed_velocity=delayed(time-torque_delay,true);
      result.delayed_torque=delayed(time-velocity_delay,false);
      if(history_.size()>1) {
        const double old_v=matched_v_,old_t=matched_t_;
        // Cross-filter the reporting paths: both then have the same assumed
        // pair of poles and summed delays. Q uses trapezoidal integration.
        matched_v_+=(result.delayed_velocity-matched_v_)*(-std::expm1(-dt/torque_tau));
        matched_t_+=(result.delayed_torque-matched_t_)*(-std::expm1(-dt/velocity_tau));
        const double a=dt/(2*observer_tau);
        qv_=((1-a)*qv_+a*(old_v+matched_v_))/(1+a);
        qt_=((1-a)*qt_+a*(old_t+matched_t_))/(1+a);
      }
      result.raw_estimate=qt_-inertia/observer_tau*(matched_v_-qv_);
      result.bounded_estimate=std::clamp(result.raw_estimate,-cap,cap);
    }
    filtered_+=(result.bounded_estimate-filtered_)*(-std::expm1(-dt/output_tau));
    result.matched_velocity=matched_v_;result.matched_torque=matched_t_;
    result.q_velocity=qv_;result.q_torque=qt_;result.filtered_estimate=filtered_;
    seen_=true;time_=time;input_v_=velocity;input_t_=torque;permission_=free;last_=result;
    return result;
  }
};
} // namespace surface_research
