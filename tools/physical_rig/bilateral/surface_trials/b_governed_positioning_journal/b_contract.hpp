#pragma once
#include "plan.hpp"
#include <cmath>
#include <stdexcept>
#include <string>
namespace b_positioning {
constexpr double duration=30., trip=.13, travel=.32, freshness=.020;
constexpr double lower=-334.6834718193886, upper=-328.99126610741183;
inline int code(double x,double lo,double hi,int n) {return int((x-lo)*n/(hi-lo));}
inline rig_plan::Target initial() {return {0.,0.,0.,819.5*5./4095.,0.};}
inline void target(const rig_plan::Target& t) {
  if(!std::isfinite(t.position)||!std::isfinite(t.velocity)||!std::isfinite(t.kp)||
     !std::isfinite(t.kd)||!std::isfinite(t.torque)||t.position!=0||t.velocity!=0||t.kp!=0||
     code(t.kd,0,5,4095)!=819||code(t.torque,-10,10,4095)<1990||code(t.torque,-10,10,4095)>2049)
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
  if(p.duration!=duration||p.axes.size()!=1||!p.axes.count(2)||p.axes.at(2).size()!=2)
    throw std::runtime_error("B governor requires two-row B-only30s lifecycle descriptor");
  const auto& rows=p.axes.at(2);
  for(size_t j=0;j<2;++j) {
    const auto& r=rows[j];target(r.target);
    if(r.time!=(j?30.:0.)||r.target.torque!=0.||r.target.kd!=initial().kd)
      throw std::runtime_error("B governor descriptor differs");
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
