#pragma once
#include "plan.hpp"
#include <cmath>
#include <stdexcept>
namespace b_positioning {
constexpr double duration=30., travel=.40, freshness=.020;
constexpr double lower=-334.6834718193886, upper=-328.99126610741183;
constexpr double near_entry=-334.67830356856865+.006;
constexpr double position_bin=25./65535.;
inline int code(double x,double lo,double hi,int n){return int((x-lo)*n/(hi-lo));}
inline rig_plan::Target initial(){return {0.,0.,0.,819.5*5./4095.,0.};}
inline void target(const rig_plan::Target&t){
 if(!std::isfinite(t.position)||!std::isfinite(t.velocity)||!std::isfinite(t.kp)||!std::isfinite(t.kd)||!std::isfinite(t.torque)||t.position!=0||t.velocity!=0||t.kp!=0||code(t.kd,0,5,4095)!=819||code(t.torque,-10,10,4095)<1990||code(t.torque,-10,10,4095)>2106)throw std::runtime_error("B surface native target boundary");
 const double v=code(t.velocity,-50,50,4095)*100./4095-50;
 const double d=code(t.kd,0,5,4095)*5./4095;
 const double f=code(t.torque,-10,10,4095)*20./4095-10;
 if(std::max(std::abs(d*(v-.5)+f),std::abs(d*(v+.5)+f))>.8)throw std::runtime_error("B full velocity domain native effort bound");
}
inline void plan(const rig_plan::Plan&p){
 if(p.duration!=duration||p.axes.size()!=1||!p.axes.count(2)||p.axes.at(2).size()!=2)throw std::runtime_error("B-only two-row30s lifecycle descriptor required");
 for(size_t j=0;j<2;++j){const auto&r=p.axes.at(2)[j];target(r.target);if(r.time!=(j?30.:0.)||r.target.torque!=0||r.target.kd!=initial().kd)throw std::runtime_error("B descriptor differs");}
}
inline void entry(double absolute,double native){
 if(!std::isfinite(absolute)||!std::isfinite(native)||std::abs(native)>12.5||absolute<lower+.15||absolute>lower+.30)throw std::runtime_error("B surface entry requires .15-.30rad lower reference clearance");
}
inline double delta(double current,double origin){constexpr double p=25.+position_bin;double d=current-origin;if(d>p/2)d-=p;if(d<-p/2)d+=p;return d;}
inline bool sample(double now,double stamp,double position,double speed,double effort,unsigned status,double anchor,bool active){
 for(double x:{now,stamp,position,speed,effort,anchor})if(!std::isfinite(x))throw std::runtime_error("B sample nonfinite");
 if(stamp<=0||now<stamp||now-stamp>=freshness||std::abs(speed)>.5||std::abs(effort)>.8||status!=(active?1U:0U)||std::abs(position)>12.5||std::abs(delta(position,anchor))>travel)throw std::runtime_error("B sample freshness/status/speed/effort/travel boundary");
 return false;
}
inline void physical(double absolute,double speed){
 if(!std::isfinite(absolute)||!std::isfinite(speed)||absolute-position_bin<lower-.05||absolute+position_bin>upper-.15||(absolute<lower+.15&&std::abs(speed)>.2))throw std::runtime_error("B surface penetration/near-face speed boundary");
}
}
