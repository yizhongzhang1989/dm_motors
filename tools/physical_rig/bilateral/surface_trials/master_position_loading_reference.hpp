#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

namespace surface_research {
// Experimental source component, not a hardware admission or a transport.
// The adapter must bind these fields to the broker route, not source assertions.
struct MasterRawSample {
  uint64_t epoch{}, received_ns{}, delivered_ns{};
  std::string token;
  std::array<uint8_t, 8> bytes{};
  bool operator==(const MasterRawSample& o) const {
    return epoch==o.epoch && received_ns==o.received_ns &&
      delivered_ns==o.delivered_ns && token==o.token && bytes==o.bytes;
  }
};

class MasterPositionLoadingReference {
 public:
  static constexpr double cap=.015, slew=.020;
  static constexpr uint64_t age_limit_ns=6000000, duration_ns=26000000000;
  struct Decision { double reference_a{}, error{}, correction{}, position{}; };

  MasterPositionLoadingReference(bool enabled, uint64_t start_ns,
      uint64_t epoch, std::string token, const MasterRawSample& entry,
      double plan_origin)
      : enabled_(enabled), start_(start_ns), previous_time_(start_ns),
        epoch_(epoch), token_(std::move(token)), origin_c_(plan_origin) {
    if (!start_ns || !std::isfinite(plan_origin) || std::abs(plan_origin)>12.5)
      throw std::invalid_argument("master reference start/origin");
    if (enabled_) {
      if (!epoch_ || token_.empty()) throw std::invalid_argument("master reference binding");
      origin_a_=validate(start_ns,entry);
      previous_=entry;
    }
  }

  Decision update(uint64_t now_ns, double planned_position, const MasterRawSample& a) {
    try {
      if (withdrawn_) throw std::runtime_error("master reference already withdrawn");
      if (now_ns<start_ || now_ns-start_>=duration_ns)
        throw std::runtime_error("master reference fixed endpoint");
      if (!std::isfinite(planned_position) || std::abs(planned_position)>12.5)
        throw std::runtime_error("master reference plan range");
      // Off means exact identity: no new feedback dependency or arithmetic.
      if (!enabled_) return {0.,0.,0.,planned_position};
      if (now_ns<previous_time_ || now_ns-previous_time_>=age_limit_ns ||
          (seen_ && now_ns==previous_time_))
        throw std::runtime_error("master reference call chronology/age");
      const double measured=validate(now_ns,a);
      if (a.received_ns<previous_.received_ns || a.delivered_ns<previous_.delivered_ns ||
          (a.received_ns==previous_.received_ns && !(a==previous_)))
        throw std::runtime_error("master reference sample chronology/identity");
      const double reference=origin_a_-(planned_position-origin_c_);
      const double error=measured-reference;
      const double desired=std::clamp(error,-cap,cap);
      const double allowance=slew*static_cast<double>(now_ns-previous_time_)*1e-9;
      const double delta=correction_+std::clamp(desired-correction_,-allowance,allowance);
      const double position=planned_position+delta;
      if (!std::isfinite(position) || std::abs(position)>12.5 || std::abs(delta)>cap)
        throw std::runtime_error("master reference corrected range");
      previous_=a; previous_time_=now_ns; correction_=delta; seen_=true;
      return {reference,error,delta,position};
    } catch (...) { withdraw(); throw; }
  }
  void withdraw() { withdrawn_=true; correction_=0.; }
  bool withdrawn() const { return withdrawn_; }

 private:
  double validate(uint64_t now_ns,const MasterRawSample& a) const {
    if (a.epoch!=epoch_ || a.token!=token_ || a.bytes[0]!=0x11 ||
        a.bytes[6]>=48 || a.bytes[7]>=48)
      throw std::runtime_error("master reference A route/epoch/status/temperature");
    if (!a.received_ns || a.received_ns>a.delivered_ns || a.delivered_ns>now_ns ||
        now_ns-a.received_ns>=age_limit_ns)
      throw std::runtime_error("master reference A freshness/delivery");
    // The raw wire status byte pins motor 1. Register replies cannot pass 0x11.
    const double velocity=((unsigned(a.bytes[3])<<4)|(a.bytes[4]>>4))*100./4095.-50.;
    if (std::abs(velocity)>.5) throw std::runtime_error("master reference A speed");
    return ((unsigned(a.bytes[1])<<8)|a.bytes[2])*25./65535.-12.5;
  }
  bool enabled_{},seen_{},withdrawn_{};
  uint64_t start_{},previous_time_{},epoch_{};
  std::string token_;
  MasterRawSample previous_;
  double origin_a_{},origin_c_{},correction_{};
};
} // namespace surface_research
