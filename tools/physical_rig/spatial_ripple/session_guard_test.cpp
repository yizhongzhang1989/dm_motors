#include "session_guard.hpp"
#include <iostream>
#include <stdexcept>
#include <limits>
using namespace spatial_ripple;
void require(bool v) { if (!v) throw std::runtime_error("session guard assertion"); }
int main() {
  const Mapping m{2, 0x12, 1, 1, false, 0, 12.5, 50, 10};
  const SessionIdentity e{m, 4, "mine", "serial", "fake", 1000000, false};
  const StateView good{m, "mine", 100, 100, true, true, true, false, false, 2, 1};
  const BusView bg{4, "serial", "fake", 1000000, false, true, true, 100};
  require(context_problem(e, good, bg, 100.002, true, true).empty());
  auto s = good; auto b = bg;
  s.source = "other"; require(context_problem(e, s, b, 100.002, true, false) == "foreign_source");
  s = good; s.source.clear(); require(context_problem(e, s, b, 100.002, true, false).empty());
  require(context_problem(e, s, b, 100.002, true, true) == "source_not_active");
  s = good; s.mapping.offset = 1; require(context_problem(e, s, b, 100.002, true, true) == "mapping_changed");
  s = good; b.epoch++; require(context_problem(e, s, b, 100.002, true, true) == "bus_identity_changed");
  b = bg; b.port = "other"; require(context_problem(e, s, b, 100.002, true, true) == "bus_identity_changed");
  b = bg; s.callback = 99.8; require(context_problem(e, s, b, 100.002, true, true) == "stale_context");
  s = good; b.callback = 99; require(context_problem(e, s, b, 100.002, true, true) == "stale_context");
  b = bg; s.feedback_rx = 100.1; require(context_problem(e, s, b, 100.002, true, true) == "missing_or_future_context");
  s = good; s.phase = 0; require(context_problem(e, s, b, 100.002, true, true) == "device_not_enabled");
  require(context_problem(e, s, b, 100.002, false, false).empty());
  s = good; s.inhibited = true; require(context_problem(e, s, b, 100.002, true, true) == "source_not_active");
  s = good; s.task_active = true; require(context_problem(e, s, b, 100.002, true, true) == "context_not_ready");
  s = good; s.feedback_rx = std::numeric_limits<double>::quiet_NaN();
  require(context_problem(e, s, b, 100.002, true, true) == "missing_or_future_context");
  require(feedback_coordinate_problem(2, true, -327., -327., m).empty());
  require(feedback_coordinate_problem(2, false, -327., -327., m) == "feedback_absolute_invalid");
  require(feedback_coordinate_problem(2, true, std::numeric_limits<double>::quiet_NaN(), -327., m) == "feedback_absolute_invalid");
  require(feedback_coordinate_problem(2, true, -327., -326., m) == "feedback_coordinate_mismatch");
  require(feedback_coordinate_problem(3, true, -327., -327., m) == "feedback_motor_identity");
  std::cout << "20 session guard checks passed\n";
}
