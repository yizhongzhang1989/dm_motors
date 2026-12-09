#pragma once
#include <cmath>
#include <cstdint>
#include <string>
#include <tuple>

namespace spatial_ripple {
struct Mapping {
  int motor{}, master{}, mode{};
  double direction{};
  bool simulated{};
  double offset{}, pmax{}, vmax{}, tmax{};
  auto tuple() const { return std::tie(motor, master, mode, direction, simulated, offset, pmax, vmax, tmax); }
  bool operator==(const Mapping &other) const { return tuple() == other.tuple(); }
};
struct SessionIdentity {
  Mapping mapping;
  std::uint64_t epoch{};
  std::string source, backend, port;
  std::uint32_t bitrate{};
  bool can_fd{};
};
struct StateView {
  Mapping mapping;
  std::string source;
  double callback{}, feedback_rx{};
  bool ready{}, feedback_fresh{}, absolute_valid{}, inhibited{}, task_active{};
  int phase{}, status{};
};
struct BusView {
  std::uint64_t epoch{};
  std::string backend, port;
  std::uint32_t bitrate{};
  bool can_fd{}, ready{}, endpoint_ready{};
  double callback{};
};
inline std::string feedback_coordinate_problem(int motor_id, bool absolute_valid,
    double absolute_position, double position, const Mapping &mapping) {
  if (motor_id != mapping.motor) return "feedback_motor_identity";
  if (!absolute_valid || !std::isfinite(absolute_position) || !std::isfinite(position))
    return "feedback_absolute_invalid";
  if (std::abs(position - (mapping.direction * absolute_position + mapping.offset)) > 1e-9)
    return "feedback_coordinate_mismatch";
  return {};
}
// Metadata is a separately observed context, not a purported Feedback field.
inline std::string context_problem(const SessionIdentity &expected, const StateView &s,
    const BusView &b, double now, bool enabled, bool own_source) {
  if (!std::isfinite(now) || !std::isfinite(s.callback) || !std::isfinite(b.callback) ||
      !std::isfinite(s.feedback_rx) || s.callback <= 0 || b.callback <= 0 ||
      now < s.callback || now < b.callback || now < s.feedback_rx)
    return "missing_or_future_context";
  if (now - s.callback > .100 || now - s.feedback_rx > .100 || now - b.callback > .500)
    return "stale_context";
  if (!(s.mapping == expected.mapping)) return "mapping_changed";
  if (b.epoch != expected.epoch || b.backend != expected.backend || b.port != expected.port ||
      b.bitrate != expected.bitrate || b.can_fd != expected.can_fd)
    return "bus_identity_changed";
  if (!b.ready || !b.endpoint_ready || !s.ready || !s.feedback_fresh || !s.absolute_valid || s.task_active)
    return "context_not_ready";
  if (enabled && (s.phase != 2 || s.status != 1)) return "device_not_enabled";
  if (!s.source.empty() && s.source != expected.source) return "foreign_source";
  if (own_source && (s.source != expected.source || s.inhibited)) return "source_not_active";
  return {};
}
} // namespace spatial_ripple
