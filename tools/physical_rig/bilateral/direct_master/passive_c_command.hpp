#pragma once
#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace direct_master {
// Transport admission only. Fresh disabled feedback, A/B controller identity,
// geometry and command bounds remain obligations of the independent monitors.
template<class Frame> bool passive_c_command_allowed(const Frame& f, bool startup_maintenance = false) {
  if (f.length != 8 || f.channel || f.fd || f.brs || f.extended || f.rtr || f.error)
    return false;
  // Drivers register all four mode-specific STOP addresses per axis. Preserve
  // all12 shutdown routes, even though only mode1 is commissioned for motion.
  const bool abc_stop_id = f.id <= 0x303 && (f.id & 255) >= 1 && (f.id & 255) <= 3;
  if (abc_stop_id && f.data[7] == 0xfd &&
      std::all_of(f.data.begin(), f.data.begin() + 7, [](uint8_t b) { return b == 0xff; }))
    return true;
  if (f.id == 1 || f.id == 2) return true;
  if (f.id == 3) return false;
  if (f.id != 2047 || f.data[0] < 1 || f.data[0] > 3 || f.data[1] != 0)
    return false;
  // Preserve the actual A200ms/B50ms/C100ms watchdogs (register9,50us units).
  // Permit only these under authenticated maintenance before supervision
  // first activates. This is not permission for bandwidth, mode or ID writes.
  constexpr uint32_t watchdog_raw[] = {0, 4000, 1000, 2000};
  const uint32_t value = uint32_t(f.data[4]) | (uint32_t(f.data[5]) << 8) |
    (uint32_t(f.data[6]) << 16) | (uint32_t(f.data[7]) << 24);
  if (startup_maintenance && f.data[2] == 0x55 && f.data[3] == 9 &&
      value == watchdog_raw[f.data[0]])
    return true;
  // Otherwise only read registers and compact feedback. In particular, device
  // address writes cannot turn another command ID into a route to C.
  if (!std::all_of(f.data.begin() + 4, f.data.begin() + 8,
                   [](uint8_t b) { return b == 0; })) return false;
  return f.data[2] == 0x33 || (f.data[2] == 0xcc && f.data[3] == 0);
}

struct PassiveScope {
  bool physical = false, isolated = false, fixed_endpoint = false, recovery = false;
  bool supervised = false, physical_datagram = false, private_datagram = false, private_qos = false;
  bool serial_rx = false, can_fd = false;
  std::string domain, local, backend, port, node_namespace, plan;
  int64_t timeout_ms = 0, duration_ms = 0, bitrate = 0, residual_axis = 0;
  double io_rate = 0, client_timeout = 0;
};

inline void validate_passive_scope(const PassiveScope& s) {
  if (!s.physical && !s.isolated) return;
  if (s.physical == s.isolated || s.fixed_endpoint || s.recovery || !s.supervised ||
      s.private_datagram || s.private_qos || !s.plan.empty() || s.can_fd ||
      s.node_namespace != "/can/main" || s.timeout_ms != 20 || s.duration_ms != 314000 ||
      s.bitrate != 1000000 || s.io_rate != 1000. || s.client_timeout != .5 || s.residual_axis != 1)
    throw std::invalid_argument("Passive C requires an exclusive finite supervised direct-master scope");
  if (s.physical) {
    if (s.domain != "0" || s.local != "0" || s.backend != "serial" ||
        s.port != "/dev/serial/by-id/usb-HDSC_CDC_Device_00000000050C-if00" ||
        !s.physical_datagram || !s.serial_rx)
      throw std::invalid_argument("Physical passive C requires the bound serial bus and independent datagram peers");
  } else if (s.domain != "209" || s.local != "1" || s.backend != "virtual" ||
             !s.port.empty() || s.physical_datagram || s.serial_rx) {
    throw std::invalid_argument("Isolated passive C requires localhost domain209 virtual transport without a device port");
  }
}
} // namespace direct_master
