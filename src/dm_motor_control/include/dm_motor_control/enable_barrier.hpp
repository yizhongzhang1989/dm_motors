#pragma once
#include "dm_motor_control/core.hpp"
#include <stdexcept>
namespace dm_motor
{
// One fixed 100 ms lifetime for both physical dispatch witnesses. The caller
// owns the transport lock, identity checks and publication. No timers, retries,
// ROS callbacks or device state are hidden in this small ordering state machine.
class EnableBarrier
{
public:
  enum class Event {None, PublishEnable, Complete};
  EnableBarrier(const Frame & initial, const Frame & enable, uint64_t now)
  : initial_(initial), enable_(enable), started_(now), not_before_(now),
    deadline_(now + 100000000)
  {
    if (!now || deadline_ < now || initial.id != enable.id || initial.channel != enable.channel ||
      initial.fd != enable.fd || initial.brs != enable.brs || enable.length != 8 ||
      enable.data[7] != 0xfc || !std::all_of(enable.data.begin(), enable.data.begin()+7,
      [](uint8_t b) {return b == 255;}))
    {throw std::invalid_argument("invalid enable barrier pair");}
  }
  bool expired(uint64_t now) const {return now < started_ || now >= deadline_;}
  uint64_t started() const {return started_;}
  uint64_t deadline() const {return deadline_;}
  const Frame & enable() const {return enable_;}
  Event observe(const Frame & f, uint64_t now)
  {
    if (complete_ || expired(now) || !f.received_steady ||
      f.received_steady < not_before_ || f.received_steady > now) {return Event::None;}
    const auto & expected = awaiting_enable_ ? enable_ : initial_;
    if (f.id != expected.id || f.channel != expected.channel || f.length != expected.length ||
      f.fd != expected.fd || f.brs != expected.brs || f.data != expected.data)
    {return Event::None;}
    if (awaiting_enable_) {complete_ = true; return Event::Complete;}
    awaiting_enable_ = true;
    // FC cannot predate the callback which authorizes its publication. Delayed
    // FC evidence from an earlier attempt cannot release the ordinary queue.
    not_before_ = now;
    return Event::PublishEnable;
  }
private:
  Frame initial_, enable_;
  uint64_t started_, not_before_, deadline_;
  bool awaiting_enable_{false}, complete_{false};
};
}
