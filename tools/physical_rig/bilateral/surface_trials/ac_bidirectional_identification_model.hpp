#pragma once
#include "vendor/plan.hpp"
#include <cmath>
#include <stdexcept>

namespace ac_bidirectional_identification
{
constexpr int end_index=13000;
constexpr int a_anchor=47057;
constexpr double initial_a=5.451173782348633;
constexpr double initial_c=8.720161437988281;
constexpr const char *profile="AC_bidirectional_AholdP164D819_CdampedD2457_F61_ARM_v3";
inline int pulse(int index,int begin) {
  const int age=index-begin;
  if(age<0 || age>450)return 0;
  const double fraction=age<150?.5*(1-std::cos(std::acos(-1.)*age/150.)):
    age<=300?1.:.5*(1+std::cos(std::acos(-1.)*(age-300)/150.));
  return static_cast<int>(std::floor(61*fraction+.5));
}
inline int force_code(int index) {
  if(index<0 || index>end_index)throw std::invalid_argument("Finite bidirectional grid required");
  return index==0?2047:2055+pulse(index,11500)-pulse(index,12250);
}
inline rig_plan::Target c_target(int index) {
  rig_plan::Target t{};t.kd=(2457+.5)*5./4095.;t.torque=index==0?0.:(force_code(index)+.5)*(20./4095.)-10.;return t;
}
inline rig_plan::Target a_target(int index) {
  if(index<0 || index>end_index)throw std::invalid_argument("Finite bidirectional A grid required");
  rig_plan::Target t{};t.position=(a_anchor+.5)*(25./65535.)-12.5;
  t.kp=(164+.5)*500./4095.;t.kd=(819+.5)*5./4095.;t.torque=index==0?0.:(2050+.5)*(20./4095.)-10.;return t;
}
}
