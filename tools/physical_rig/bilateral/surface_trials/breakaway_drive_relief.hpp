#pragma once
#include "dm_motor_bilateral_control/bilateral.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research {
// One research hypothesis. Native position confirms breakaway before removing
// a bounded amount of same-direction drive. This is not a friction calibration
// or a physical speed/passivity guarantee across delayed actuator feedback.
class BreakawayDriveRelief {
 public:
  void reset(){*this=BreakawayDriveRelief{};}
  int active_direction()const{return active_;}
  double time()const{return time_;}
  double apply(dm_motor_bilateral_control::Output& output,
      const dm_motor_bilateral_control::Sample& sample,
      const dm_motor_bilateral_control::AxisLimits& axis,double weight){
    auto pending=*this;auto proposed=output;
    const double change=pending.propose(proposed,sample,axis,weight);
    *this=pending;output=proposed;return change;
  }
 private:
  bool seen_{},armed_{};
  int active_{};
  double time_{},position_{},velocity_{},start_{},low_{},high_{},anchor_{};
  uint64_t sequence_{};
  double propose(dm_motor_bilateral_control::Output& output,
      const dm_motor_bilateral_control::Sample& s,
      const dm_motor_bilateral_control::AxisLimits& axis,double weight){
    axis.validate();
    if(!std::isfinite(s.time)||s.time<0||!std::isfinite(s.position)||
        !std::isfinite(s.velocity)||!std::isfinite(weight)||weight<0||weight>1)
      throw std::invalid_argument("Finite breakaway sample and contact weight required");
    if(weight==1.){reset();return 0.;}
    if(seen_&&(s.time<time_||s.time-time_>.020+1e-12))
      throw std::invalid_argument("Breakaway feedback gap/order violated");
    if(seen_&&s.time==time_&&(s.position!=position_||s.velocity!=velocity_||s.sequence!=sequence_))
      throw std::invalid_argument("Duplicate breakaway timestamp changed sample");
    auto& target=output.targets[1];
    const auto encode=[&](const dm_motor::Command& c){
      dm_motor::Command native{axis.direction*(c.p-axis.offset),axis.direction*c.v,c.kp,c.kd,axis.direction*c.t};
      dm_motor::validate_command(native,axis.mapping,axis.command);
      return dm_motor::mit_frame(2,native,axis.mapping);
    };
    const auto before=encode(target);const auto d=dm_motor::decode_mit(before,axis.mapping);
    if(d.kp!=0.)throw std::invalid_argument("Breakaway relief requires native P0");
    const double drive=axis.direction*(d.t+d.kd*d.v);
    const double centered=s.velocity+axis.direction*axis.mapping.v/4095.;
    const double pbin=2*axis.mapping.p/65535.;
    if(active_&&(drive*active_<=0.||centered*active_<-1e-12))active_=0;
    if(!seen_){start_=s.time;low_=high_=anchor_=s.position;}
    else if(s.time>time_){
      const double travel=s.position-anchor_;
      if(armed_&&std::abs(travel)>=2*pbin-1e-12){
        const int direction=travel>0?1:-1;
        if(drive*direction>=.18&&centered*direction>=-1e-12)active_=direction;
        armed_=false;start_=s.time;low_=high_=s.position;anchor_=s.position;
      }else if(!armed_){
        low_=std::min(low_,s.position);high_=std::max(high_,s.position);
        if(high_-low_>pbin+1e-12){start_=s.time;low_=high_=s.position;}
        if(s.time-start_>=.020-1e-12){armed_=true;anchor_=s.position;active_=0;}
      }
    }
    seen_=true;time_=s.time;position_=s.position;velocity_=s.velocity;sequence_=s.sequence;
    if(!active_||drive*active_<=0.||centered*active_<-1e-12)return 0.;
    const double bin=2*axis.mapping.t/4095.;
    // Whole codes; actual reduction never exceeds the fixed 0.10Nm bound.
    const int removal=int(std::floor(std::min(.10*(1.-weight),drive*active_)/bin+1e-12));
    if(removal<=0)return 0.;
    const int original=((before.data[6]&15)<<8)|before.data[7];
    const int next=original-int(axis.direction)*active_*removal;
    if(next<0||next>4095)throw std::invalid_argument("Breakaway FF headroom exhausted");
    auto command=target;command.t=axis.direction*(next==4095?axis.mapping.t:-axis.mapping.t+(next+.5)*bin);
    const auto after=encode(command);
    for(unsigned i=0;i<6;++i)if(before.data[i]!=after.data[i])throw std::runtime_error("Breakaway non-FF field changed");
    if((before.data[6]&240)!=(after.data[6]&240)||(((after.data[6]&15)<<8)|after.data[7])!=next)
      throw std::runtime_error("Breakaway code mismatch");
    const auto actual=dm_motor::decode_mit(after,axis.mapping);
    const double change=axis.direction*(actual.t-d.t);
    const double full=actual.t+actual.kd*(actual.v-axis.direction*s.velocity);
    if(change*centered>1e-12||std::abs(change)>.10*(1-weight)+1e-12||std::abs(full)>.8+1e-12)
      throw std::runtime_error("Breakaway drive/effort guard violated");
    target=command;output.estimated_torque[1]+=change;output.raw_torque[1]+=change;
    return change;
  }
};
} // namespace surface_research
