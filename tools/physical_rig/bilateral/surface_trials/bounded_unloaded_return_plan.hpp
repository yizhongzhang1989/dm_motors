#pragma once
#include "bounded_unloaded_return.hpp"
#include "plan.hpp"

namespace surface_research::bounded_unloaded_return {
inline int gain_code(size_t index) {
  if(index>13000) throw std::runtime_error("Exact500Hz26s source index required");
  if(index<=9000) return 246;
  if(index>=9250) return 82;
  const double u=(index-9000)/250.;
  const double smooth=u*u*u*(10.+u*(-15.+6.*u));
  return int(std::floor(246.-164.*smooth+.5));
}
inline void validate_plan(const rig_plan::Plan& plan) {
  if(plan.duration!=26. || plan.axes.size()!=1 || !plan.axes.count(3) || plan.axes.at(3).size()!=13001)
    throw std::runtime_error("Bounded return requires exact26s C-only500Hz plan");
  const auto& knots=plan.axes.at(3);
  for(size_t i=0;i<knots.size();++i) {
    const auto& k=knots[i];const auto& t=k.target;
    if(k.time!=i/500. || t.kp!=gain(gain_code(i)) || t.kd!=kd || t.velocity!=0. || t.torque!=0.)
      throw std::runtime_error("Bounded return requires exact declared gain schedule and D2457 V0 FF0");
    if(!std::isfinite(t.position) || t.position<-12.5 || t.position>12.5)
      throw std::runtime_error("Bounded return position outside native range");
    const int code=int(std::floor((t.position+12.5)/bin));
    if(code<0 || code>=65535 || std::abs(t.position-center(code))>1e-10)
      throw std::runtime_error("Bounded return plan requires interior native midpoints");
  }
}
}
