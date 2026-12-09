#pragma once

#include <dm_motor_control/core.hpp>
#include <stdexcept>

namespace surface_research
{
// Model-only, normal C withdrawal. The two nearest torque codes bracket zero;
// this is not an instantaneous zero-torque command or a passivity guarantee.
// Startup and emergency commands must not call this helper.
inline dm_motor::Frame balanced_neutral_frame(
  const dm_motor::Frame & zero, uint64_t ordinal)
{
  constexpr std::array<uint8_t, 8> expected{{0x7f, 0xff, 0x7f, 0xf0, 0, 0, 7, 0xff}};
  if (zero.id != 3 || zero.length != 8 || zero.channel || zero.fd || zero.brs ||
    zero.data != expected)
  {throw std::invalid_argument("Balanced neutral requires exact C zero MIT frame");}
  auto frame = zero;
  if (ordinal % 2) {frame.data[6] = 8; frame.data[7] = 0;}
  return frame;
}
}  // namespace surface_research
