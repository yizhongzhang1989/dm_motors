#pragma once
#include "static_raw_feedback.hpp"
namespace surface_research::feedback_pose {
template<class Frame>
std::optional<StaticRawFeedback> raw_feedback(const Frame& frame,unsigned motor) {
  if((motor!=1&&motor!=3)||frame.data.size()!=8||(frame.data[0]&15)!=motor)
    throw std::runtime_error("pose raw motor route");
  auto normalized=frame;normalized.data[0]=(normalized.data[0]&0xf0)|3;
  auto value=surface_research::static_raw_feedback(normalized);
  if(value)for(unsigned i=0;i<8;++i)value->data[i]=frame.data[i];
  return value;
}
}
