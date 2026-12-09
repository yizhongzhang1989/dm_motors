#pragma once
#include <array>
#include <cstdint>
namespace dm_motor_control {
// Before arming the 4ms motion guard, establish continuous native feedback
// while the driver emits its existing neutral C brake. No grace period is
// added to the armed guard or to the original 20ms handoff deadline.
class NativeStartGate {
 public:
  void begin(uint64_t now) {begin_=now; streams_={};}
  void observe(unsigned axis,uint64_t acquired) {
    if(axis>=2 || acquired<=begin_)return;
    auto &s=streams_[axis];
    if(s.last && acquired<=s.last)return;
    if(!s.last || acquired-s.last>=4000000) {s.first=acquired;s.count=0;}
    s.last=acquired;++s.count;
  }
  bool ready(uint64_t now) const {
    if(!begin_ || now<begin_ || now-begin_>=20000000)return false;
    for(const auto &s:streams_)
      if(s.count<4 || s.last-s.first<6000000 || now<s.last || now-s.last>=2000000)return false;
    return true;
  }
 private:
  struct Stream {uint64_t first{},last{};unsigned count{};};
  uint64_t begin_{};std::array<Stream,2> streams_{};
};
}
