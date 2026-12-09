#pragma once
#include "plan.hpp"
#include <cstdint>
#include <iomanip>
#include <ostream>
#include <stdexcept>
#include <vector>

namespace b_journal {
// At most 501 ARM + 15001 GO ticks (1s +30s at2ms), one NEUTRAL.
// A fresh GO origin can add a boundary tick; 16016 leaves explicit spare room.
constexpr size_t capacity = 16016;
struct Record {
  int axis{}, operation{};
  uint64_t sequence{}, request_id{};
  double elapsed{}, arm_elapsed{}, sample_elapsed{}, before{}, after{};
  int32_t stamp_sec{};
  uint32_t stamp_nanosec{};
  rig_plan::Target target{};
  uint64_t governor_ticks{}, feedback_ns{};
  double accumulator{}, velocity{}, age{};
  int force_code{},surface_phase{};double decision_position{};
  bool neutral{}, preparing{};
};
template<size_t N=capacity> class Store {
  static_assert(N>=2);
  std::vector<Record> rows_;
  size_t used_{};
public:
  Store():rows_(N) {
    // Commit initialized pages before READY. Capture never grows this vector.
    volatile unsigned char *p=reinterpret_cast<volatile unsigned char*>(rows_.data());
    for(size_t i=0;i<sizeof(Record)*N;i+=4096)p[i]=p[i];
  }
  void require_target_room() const {
    if(used_>=N-1)throw std::runtime_error("B journal target capacity exhausted");
  }
  void append(const Record&r) {
    if(!r.neutral)require_target_room();
    if(used_>=N)throw std::runtime_error("B journal terminal capacity exhausted");
    rows_[used_++]=r;
  }
  size_t size() const {return used_;}
  const Record& at(size_t i)const{return rows_.at(i);}
};
inline void serialize(std::ostream& log,const Record&r,const std::string& quoted_source) {
  log << std::setprecision(17)
      << "{\"axis\":" << r.axis << ",\"sequence\":" << r.sequence
      << ",\"request_id\":" << r.request_id
      << ",\"message_type\":" << (r.neutral ? "\"MotorRequest\"" : "\"MotorSetpoint\"")
      << ",\"operation\":" << r.operation << ",\"source\":" << quoted_source
      << ",\"elapsed\":" << r.elapsed << ",\"arm_elapsed\":" << r.arm_elapsed
      << ",\"sample_elapsed\":" << r.sample_elapsed
      << ",\"monotonic_before\":" << r.before << ",\"monotonic_after\":" << r.after
      << ",\"publish_duration\":" << r.after-r.before
      << ",\"stamp_sec\":" << r.stamp_sec << ",\"stamp_nanosec\":" << r.stamp_nanosec
      << ",\"mode\":1,\"position\":" << r.target.position << ",\"velocity\":" << r.target.velocity
      << ",\"kp\":" << r.target.kp << ",\"kd\":" << r.target.kd << ",\"torque\":" << r.target.torque
      << ",\"surface_phase\":" << r.surface_phase << ",\"decision_native_position\":" << r.decision_position
      << ",\"governor_ticks\":" << r.governor_ticks << ",\"governor_accumulator\":" << r.accumulator
      << ",\"governor_force_code\":" << r.force_code << ",\"decision_feedback_ns\":" << r.feedback_ns
      << ",\"decision_velocity\":" << r.velocity << ",\"decision_feedback_age\":" << r.age
      << ",\"valid_for\":0.050000000000000003,\"hold_until_lease_expiry\":false,\"phase\":"
      << (r.neutral ? "\"neutral\"" : r.preparing ? "\"arming\"" : "\"plan\"") << "}\n";
  if(!log)throw std::runtime_error("command_log_write_failed");
}
}
