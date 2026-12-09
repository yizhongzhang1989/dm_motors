#pragma once
#include "vendor/plan.hpp"
#include <cmath>
#include <stdexcept>
namespace ac_position40_identification {
constexpr int end_index=13000,a_anchor=47057,c_anchor=55626;
constexpr double initial_a=5.451173782348633,initial_c=8.720161437988281;
constexpr const char *profile="AC_bidirectional_AholdP164D514_CpositionP328D128_Q86_v1";
inline int delta(int index) {
  if(index<0 || index>end_index)throw std::invalid_argument("Finite position grid required");
  if(index>12100)return -delta(24200-index);
  double value;
  if(index<11500 || index>12700)value=0.;
  else if(index<=11800)value=86*.5*(1-std::cos(std::acos(-1.)*(index-11500)/300.));
  else if(index<=12400)value=86*std::cos(std::acos(-1.)*(index-11800)/600.);
  else value=-86*.5*(1+std::cos(std::acos(-1.)*(index-12400)/300.));
  return value>=0?static_cast<int>(std::floor(value+.5)):-static_cast<int>(std::floor(-value+.5));
}
inline int position_code(int index) {return c_anchor+delta(index);}
inline int force_code(int index) {delta(index);return 2047;}
inline rig_plan::Target c_target(int index) {
  rig_plan::Target t{};t.position=(position_code(index)+.5)*25./65535.-12.5;
  t.kp=(328+.5)*500./4095.;t.kd=(128+.5)*5./4095.;return t;
}
inline rig_plan::Target a_target(int index) {
  delta(index);rig_plan::Target t{};t.position=(a_anchor+.5)*(25./65535.)-12.5;
  t.kp=(164+.5)*500./4095.;t.kd=(514+.5)*5./4095.;
  t.torque=index==0?0.:(2049+.5)*(20./4095.)-10.;return t;
}
}
