#pragma once

#include <array>
#include <algorithm>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include "can_bus/transport.hpp"

namespace dm_motor
{
// Wire-format limit. Operating gains belong to the controller configuration,
// not a second, smaller protocol limit hidden in the driver.
constexpr double max_kd = 5.0;
struct Frame
{
  uint16_t id{0};
  std::array<uint8_t, 8> data{};
  uint8_t length{8};
  uint8_t channel{0};
  bool fd{false};
  bool brs{false};
  uint64_t received_steady{0};
};
// Narrow optional-observation lane. This cannot encode writes, ENABLE, generic
// maintenance, other motor routes, or an additional reader on the same slot.
inline bool position_observation_request_allowed(const Frame & f, uint8_t motor)
{
  return motor && f.id == 0x7ff && f.length == 8 && !f.channel && !f.brs && !f.fd &&
         f.data[0] == motor && f.data[1] == 0 && f.data[2] == 0x33 &&
         (f.data[3] == 80 || f.data[3] == 81) &&
         std::all_of(f.data.begin() + 4, f.data.end(), [](uint8_t b) {return b == 0;});
}
struct Mapping {double p{12.5}, v{30.0}, t{10.0};};
struct Command {double p{0}, v{0}, kp{0}, kd{0}, t{0};};
struct Feedback
{
  uint8_t status{0};
  double p{0}, v{0}, t{0};
  uint8_t mos{0}, rotor{0};
};
struct Limits
{
  // Zero selects mapping limits; non-MIT float positions instead use float32 range.
  double p{0.0}, v{0.0}, t{0.0}, kp{500.0}, kd{max_kd};
};
void validate_mapping(const Mapping & mapping);
Limits resolve_limits(const Mapping & mapping, Limits limits);
void validate_command(const Command & command, const Mapping & mapping, const Limits & limits);
Frame mit_frame(uint8_t id, const Command & command, const Mapping & mapping);
Command decode_mit(const Frame & frame, const Mapping & mapping);
Frame special_frame(uint16_t id, uint8_t opcode);
Frame query_frame(uint8_t id);
Frame feedback_frame(uint8_t id, uint16_t master, const Feedback & feedback, const Mapping & mapping);
std::optional<Feedback> decode_feedback(
  const Frame & frame, uint8_t id, uint16_t master, const Mapping & mapping);
std::array<uint8_t, 30> serial_packet(const Frame & frame);
// Official legacy u2can compatibility: short CAN payloads are sent as eight-byte
// frames with zero padding. This does not provide native four-byte adapter frames.
Frame legacy_serial_frame(const Frame & frame);
class SerialParser
{
public:
  std::vector<Frame> feed(const uint8_t * data, size_t length);
private:
  can_bus::SerialParser parser_;
};
// Broker dispatch evidence for the optional native position observation.
// tx_steady is an observed physical-transport dispatch time, never enqueue time.
struct PositionReadDispatch
{
  uint64_t read_id{0}, tx_steady{0};
  bool ambiguous{false};
};
// Exact broker request identity has already been checked by the transport.
// This proves only that a queued position80/output81 read was erased by a registered STOP.
struct PositionReadRemoval
{
  uint64_t read_id{0}, removed_steady{0};
  bool ambiguous{false};
};
class Transport
{
public:
  virtual ~Transport() = default;
  virtual void send(const Frame & frame) = 0;
  // Synchronous transports retain their ordered sends. Remote transports must
  // preserve the initial-target/ENABLE boundary across their queues.
  virtual void send_enable(const Frame & initial, const Frame & enable)
  {send(initial); send(enable);}
  virtual std::vector<Frame> receive() = 0;
  virtual bool maintenance_available() const {return true;}
  virtual bool activity_available() const {return true;}
  virtual bool prepare_maintenance() {return true;}
  virtual bool maintenance_blocked() const {return false;}
  // Bind only after mode and mapping are confirmed. A missing frame withdraws
  // the fallback during uncertain mode changes. Remote transports acknowledge
  // this binding before allowing a new enable request.
  virtual void set_neutral_frame(const std::optional<Frame> &) {}
  // Default-off native MIT telemetry: only own selected read-only register80/81,
  // broker priority3. Existing transports retain their send/receive behavior.
  virtual bool native_position_observation_supported() const {return false;}
  virtual bool try_send_native_position_read(const Frame &, uint64_t, uint64_t) {return false;}
  virtual std::vector<PositionReadDispatch> take_position_read_dispatches() {return {};}
  virtual std::vector<PositionReadRemoval> take_position_read_removals() {return {};}
  virtual void cancel_position_read(uint64_t) {}
};
enum class Phase : uint8_t {Disabled, Enabling, Enabled, Stopping, Fault};
double steady_seconds();
}  // namespace dm_motor
