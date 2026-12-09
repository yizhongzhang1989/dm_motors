#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

namespace surface_research {
// B compact motor feedback on the already registered, epoch-bound client RX
// route. Register replies are not motor samples. Position is the native MIT
// coordinate, not a reconstructed multi-turn or output-encoder position.
struct StaticRawFeedback {
  uint64_t received_ns{};
  double receive_time{}, native_position{}, velocity{}, torque{};
  unsigned status{}, mos_temperature{}, rotor_temperature{};
  std::array<uint8_t, 8> data{};
};

template<class Frame>
std::optional<StaticRawFeedback> static_raw_feedback(const Frame & frame) {
  if (frame.can_id != 0 || frame.channel || frame.extended || frame.rtr ||
      frame.error || frame.fd || frame.brs || frame.length != 8 || frame.data.size() != 8) {
    throw std::runtime_error("static raw feedback frame boundary");
  }
  const auto & d = frame.data;
  if ((d[0] & 15) != 2) {
    throw std::runtime_error("static raw feedback wrong motor route");
  }
  if (d[0] == 2 && d[1] == 0 && (d[2] == 0x33 || d[2] == 0x55 || d[2] == 0xaa)) {
    return std::nullopt;
  }
  if (!frame.received_steady || (d[0] >> 4) > 1) {
    throw std::runtime_error("static raw feedback time or status boundary");
  }
  StaticRawFeedback sample;
  sample.received_ns = frame.received_steady;
  sample.receive_time = static_cast<double>(sample.received_ns) * 1e-9;
  sample.native_position = ((unsigned(d[1]) << 8) | d[2]) * 25. / 65535. - 12.5;
  sample.velocity = ((unsigned(d[3]) << 4) | (d[4] >> 4)) * 100. / 4095. - 50.;
  sample.torque = (((unsigned(d[4]) & 15) << 8) | d[5]) * 20. / 4095. - 10.;
  sample.status = d[0] >> 4;
  sample.mos_temperature = d[6];
  sample.rotor_temperature = d[7];
  for (unsigned i = 0; i < 8; ++i) {sample.data[i] = d[i];}
  return sample;
}

inline std::string static_raw_hex(const StaticRawFeedback & sample) {
  constexpr char digits[] = "0123456789abcdef";
  std::string result(16, '0');
  for (unsigned i = 0; i < 8; ++i) {
    result[2*i] = digits[sample.data[i] >> 4];
    result[2*i+1] = digits[sample.data[i] & 15];
  }
  return result;
}
}  // namespace surface_research
