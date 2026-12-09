#pragma once
#include <dm_motor_control/core.hpp>
#include <array>
#include <cstdint>
#include <stdexcept>

namespace surface_research {
// Offline input contrast, NOT the production source-NEUTRAL operation.
// Phase0 is the old floor neutral. +/-1 alternate FF2047/2048, beginning
// negative/positive. The caller counts only actual sent withdrawal frames.
// No speed/position feedback and no tuning of the withdrawal shape.
inline dm_motor::Frame c_withdrawal_frame(const dm_motor::Frame& original,
    int phase,uint64_t sent_index) {
  const std::array<uint8_t,8> neutral{{0x7f,0xff,0x7f,0xf0,0,0,0x07,0xff}};
  if ((phase!=-1 && phase!=0 && phase!=1) || original.id!=3 ||
      original.length!=8 || original.channel!=0 || original.fd || original.brs ||
      original.data!=neutral)
    throw std::invalid_argument("Fixed C withdrawal requires original neutral frame and phase -1/0/1");
  auto frame=original;
  if(phase) {
    const bool positive=(phase==1)!=(sent_index%2==1);
    const unsigned code=positive ? 2048 : 2047;
    frame.data[6]=(frame.data[6]&0xf0)|(code>>8);
    frame.data[7]=code&255;
  }
  return frame;
}
} // namespace surface_research
