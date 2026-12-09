// Narrow ABI for the exact finite model policy. No device or transport I/O.
#include "c_onset_probe.hpp"
#include <cstdio>
#include <exception>
#include <new>

namespace {
thread_local char error[256]{};
struct Handle {
  c_onset_probe::Policy policy;
  bool failed{false};
  Handle(double start, double origin, int direction, int axis = 3, bool output = false, bool joint = false)
      : policy(start, origin, direction, c_onset_probe::Historical491128,
               joint ? c_onset_probe::OpposedAJointMotion : output ? c_onset_probe::OpposedAOutputMotion :
               axis == 1 ? c_onset_probe::OpposedAAxisOnset : c_onset_probe::CAxisOnset) {}
};
void fail(Handle* h, const char* message) noexcept {
  if (h) h->failed = true;
  std::snprintf(error, sizeof(error), "%s", message);
}
template <typename F> int invoke(void* pointer, F action) noexcept {
  auto* h = static_cast<Handle*>(pointer);
  if (!h || h->failed) { fail(h, "null or failed onset policy"); return -1; }
  try { action(*h); error[0] = 0; return 0; }
  catch (const std::exception& e) { fail(h, e.what()); }
  catch (...) { fail(h, "unknown onset policy exception"); }
  return -1;
}
} // namespace

extern "C" {
unsigned onset_abi_version() noexcept { return 1; }
unsigned onset_witness_abi_version() noexcept { return 1; }
unsigned onset_output_motion_abi_version() noexcept { return 1; }
unsigned onset_joint_motion_abi_version() noexcept { return 1; }
const char* onset_error() noexcept { return error; }
void* onset_create(double start, double origin, int direction) noexcept {
  if (direction != -1 && direction != 1) {
    fail(nullptr, "signed direction required"); return nullptr;
  }
  try { auto* h = new Handle(start, origin, direction); error[0] = 0; return h; }
  catch (const std::exception& e) { fail(nullptr, e.what()); }
  catch (...) { fail(nullptr, "unknown onset construction exception"); }
  return nullptr;
}
void* onset_create_for_axis(double start, double origin, int direction, int axis) noexcept {
  if ((direction != -1 && direction != 1) || (axis != 1 && axis != 3)) {
    fail(nullptr, "signed direction and A/C observation axis required"); return nullptr;
  }
  try { auto* h = new Handle(start, origin, direction, axis); error[0] = 0; return h; }
  catch (const std::exception& e) { fail(nullptr, e.what()); }
  catch (...) { fail(nullptr, "unknown onset construction exception"); }
  return nullptr;
}
int onset_brake_for_travel_reserve(void* pointer) noexcept {
  return invoke(pointer, [](Handle& h) { h.policy.brake_for_travel_reserve(); });
}
void* onset_create_output_motion(double start, int direction) noexcept {
  if (direction != -1 && direction != 1) {
    fail(nullptr, "signed direction required"); return nullptr;
  }
  try { auto* h = new Handle(start, 0., direction, 1, true); error[0] = 0; return h; }
  catch (const std::exception& e) { fail(nullptr, e.what()); }
  catch (...) { fail(nullptr, "unknown output witness construction exception"); }
  return nullptr;
}
int onset_observe_output(void* pointer, double receive, uint64_t sequence,
                         double position) noexcept {
  return invoke(pointer, [&](Handle& h) { h.policy.observe_output(receive, sequence, position); });
}
void* onset_create_joint_motion(double start, int direction) noexcept {
  if (direction != -1 && direction != 1) { fail(nullptr, "signed direction required"); return nullptr; }
  try { auto* h = new Handle(start, 0., direction, 1, true, true); error[0] = 0; return h; }
  catch (const std::exception& e) { fail(nullptr, e.what()); }
  catch (...) { fail(nullptr, "unknown joint witness construction exception"); }
  return nullptr;
}
int onset_step_observed(void* pointer, int tick, double now, int32_t* output, size_t count) noexcept {
  return invoke(pointer, [&](Handle& h) {
    if (!output || count != 8) throw std::invalid_argument("eight output fields required");
    const auto t = h.policy.at_observed(tick, now);
    output[0] = t.phase; output[1] = t.torque_code; output[2] = t.damping_code;
    output[3] = t.reason; output[4] = t.velocity_code;
    output[5] = t.a_velocity_code; output[6] = t.a_damping_code;
    output[7] = t.a_torque_code;
  });
}
int onset_observe(void* pointer, double receive, uint64_t sequence,
                  double position, double velocity) noexcept {
  return invoke(pointer, [&](Handle& h) {
    if (!sequence) throw std::invalid_argument("positive feedback sequence required");
    h.policy.observe(receive, sequence, position, velocity);
  });
}
int onset_step(void* pointer, int tick, int32_t* output, size_t count) noexcept {
  return invoke(pointer, [&](Handle& h) {
    if (!output || count != 8) throw std::invalid_argument("eight output fields required");
    const auto t = h.policy.at(tick);
    output[0] = t.phase; output[1] = t.torque_code; output[2] = t.damping_code;
    output[3] = t.reason; output[4] = t.velocity_code;
    output[5] = t.a_velocity_code; output[6] = t.a_damping_code;
    output[7] = t.a_torque_code;
  });
}
void onset_destroy(void* pointer) noexcept { delete static_cast<Handle*>(pointer); }
}
