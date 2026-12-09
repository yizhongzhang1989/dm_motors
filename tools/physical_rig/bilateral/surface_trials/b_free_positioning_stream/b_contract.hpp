#pragma once
#include "plan.hpp"
#include <cmath>
#include <stdexcept>
#include <string>
namespace b_positioning {
constexpr double duration=6., trip=.13, travel=.32, freshness=.020;
constexpr double lower=-334.6834718193886, upper=-328.99126610741183;
inline int code(double x,double lo,double hi,int n) {return int((x-lo)*n/(hi-lo));}
inline rig_plan::Target expected(double time) {
  int ff=2047;
  if(time>=.002)ff=2049;
  if(time>=.3) {
    int i=std::min(100,int(std::floor((time-.3)*500+1e-8)));
    ff=2049-((59*i+50)/100);
  }
  return {0.,0.,0.,(819.5)*5/4095.,time<.002?0.:(ff+.5)*20/4095.-10.};
}
inline void target(const rig_plan::Target& t) {
  if(!std::isfinite(t.position)||!std::isfinite(t.velocity)||!std::isfinite(t.kp)||
     !std::isfinite(t.kd)||!std::isfinite(t.torque)||t.position!=0||t.velocity!=0||t.kp!=0||
     code(t.kd,0,5,4095)!=819||std::abs(t.torque)>.3)
    throw std::runtime_error("B P0 fixed native target boundary");
  // Exact encoded target over the original supervised +/-0.5 rad/s domain.
  // Not a calibrated physical torque bound or an acceleration guarantee.
  const double v=code(t.velocity,-50,50,4095)*100./4095-50;
  const double d=code(t.kd,0,5,4095)*5./4095;
  const double f=code(t.torque,-10,10,4095)*20./4095-10;
  if(std::max(std::abs(d*(v-.5)+f),std::abs(d*(v+.5)+f))>.8)
    throw std::runtime_error("B target exceeds full supervised velocity-domain estimate");
}
inline void plan(const rig_plan::Plan& p) {
  if(p.duration!=duration||p.axes.size()!=1||!p.axes.count(2)||p.axes.at(2).size()!=104)
    throw std::runtime_error("B positioning requires exact104row B-only6s plan");
  const auto& rows=p.axes.at(2);
  for(size_t j=0;j<rows.size();++j) {
    const double wanted=j==0?0.:j==1?.002:j==103?6.:(150.+j-2)/500.;
    if(std::abs(rows[j].time-wanted)>1e-12)throw std::runtime_error("B plan time differs");
    target(rows[j].target);
    const auto e=expected(rows[j].time);
    if(j!=103 && (rows[j].target.kd!=e.kd||rows[j].target.torque!=e.torque))
      throw std::runtime_error("B plan target differs");
    if(j==103 && rows[j].target.torque!=0.)throw std::runtime_error("B sentinel differs");
  }
}
inline void entry(double absolute,double native) {
  if(!std::isfinite(absolute)||!std::isfinite(native)||std::abs(native)>12.5||
      absolute-travel<lower+.15||absolute+travel>upper-.15)
    throw std::runtime_error("B entry cannot contain full local free-space envelope");
}
inline double delta(double current,double origin) {
  constexpr double period=25.+25./65535.;
  double d=current-origin;
  if(d>period/2)d-=period;
  if(d<-period/2)d+=period;
  return d;
}
inline bool sample(double now,double stamp,double position,double speed,double effort,
    unsigned status,double anchor,bool active) {
  for(double x:{now,stamp,position,speed,effort,anchor})if(!std::isfinite(x))
    throw std::runtime_error("B sample nonfinite");
  if(stamp<=0||now<stamp||now-stamp>=freshness||std::abs(speed)>.5||std::abs(effort)>.8||
     status!=(active?1U:0U)||std::abs(position)>12.5||std::abs(delta(position,anchor))>travel)
    throw std::runtime_error("B sample freshness/status/speed/effort/travel boundary");
  return delta(position,anchor)<=-trip;
}
} // namespace b_positioning
