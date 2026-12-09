#include "plan.hpp"

#include <iostream>
#include <limits>

namespace {
constexpr const char *header = "time,axis,position,velocity,kp,kd,torque\n";
int assertions = 0;
void check(bool value, const std::string &message) {
  ++assertions;
  if (!value) throw std::runtime_error(message);
}
rig_plan::Plan parse(const std::string &rows, bool with_header = true) {
  std::istringstream input((with_header ? header : "") + rows);
  return rig_plan::parse(input);
}
void rejects(const std::string &rows, const std::string &message, bool with_header = true) {
  bool rejected = false;
  try { parse(rows, with_header); }
  catch (const std::runtime_error &) { rejected = true; }
  check(rejected, message);
}
void parser_and_zoh() {
  // Rows may interleave axes. No coupling, interpolation or inferred wrapping
  // may alter a requested setpoint, including a large finite velocity/effort.
  const auto plan = parse(
    "0,1,1,0,500,5,0\n"
    "0,3,-2,0,0,0,0\n"
    "0.1,1,2,100,20,0.2,-100\n"
    "0.2,3,7,8,9,1,2\n"
    "0.5,1,999,999,500,5,999\n"
    "0.5,3,999,999,500,5,999\n");
  check(plan.axes.size() == 2 && plan.duration == .5, "Per-axis plan duration");
  const auto start = plan.sample(1, 0);
  check(start.position == 1 && start.velocity == 0 && start.kp == 500 &&
        start.kd == 5 && start.torque == 0, "Initial target and full native gain ranges");
  check(plan.sample(1, .099999).position == 1, "ZOH before boundary");
  check(plan.sample(1, .1).position == 2, "ZOH exact boundary");
  check(plan.sample(3, .1).position == -2, "Independent per-axis boundaries");
  check(plan.sample(3, .2).position == 7, "Second axis boundary");
  check(plan.sample(1, .499999).torque == -100, "Last active interval");
  const auto end = plan.sample(1, .5);
  check(end.position == 0 && end.velocity == 0 && end.kp == 0 && end.kd == 0 && end.torque == 0,
    "Terminal marker must never be published as motion");
  check(plan.sample(3, 10).torque == 0, "Late scheduler tick remains neutral");
  bool bad_time = false;
  try { plan.sample(1, std::numeric_limits<double>::quiet_NaN()); }
  catch (const std::runtime_error &) { bad_time = true; }
  check(bad_time, "Reject non-finite lookup time");
  rejects("0,1,0,1,0,0,0\n1,1,0,0,0,0,0\n", "Nonzero initial velocity cannot ARM");
  rejects("0,1,0,0,0,0,1\n1,1,0,0,0,0,0\n", "Nonzero initial torque cannot ARM");
  rejects("", "Empty axes");
  rejects("0,1,0,0,0,0,0\n", "Missing positive endpoint");
  rejects("0.1,1,0,0,0,0,0\n1,1,0,0,0,0,0\n", "Missing zero start");
  rejects("0,1,0,0,0,0,0\n0,1,1,0,0,0,0\n", "Repeated per-axis time");
  rejects("0,1,0,0,0,0,0\n1,1,0,0,0,0,0\n0.5,1,0,0,0,0,0\n", "Decreasing per-axis time");
  rejects("0,1,0,0,0,0,0\n1,1,0,0,0,0,0\n0,2,0,0,0,0,0\n2,2,0,0,0,0,0\n",
    "Mismatched endpoints");
  rejects("Time,axis,position,velocity,kp,kd,torque\n", "Strict header", false);
  rejects("0,4,0,0,0,0,0\n1,4,0,0,0,0,0\n", "Unknown axis");
  rejects("0,1,0,0,0,0\n", "Missing column");
  rejects("0,1,0,0,0,0,0,extra\n", "Extra column");
  rejects("0,1,0,0,0,0,\n", "Empty number");
  rejects("-0.1,1,0,0,0,0,0\n", "Negative time");
  for (const std::string invalid : {"nan", "inf", "-inf", "1junk", "1e9999"}) {
    rejects("0,1,0," + invalid + ",0,0,0\n", "Non-finite/malformed velocity");
  }
  for (const std::string gains : {"-1,0", "500.1,0", "0,-0.01", "0,5.01"}) {
    rejects("0,1,0,0," + gains + ",0\n", "Invalid native gains");
  }
  check(parse("time,axis,position,velocity,kp,kd,torque\r\n0,2,0,0,0,0,0\r\n1,2,0,0,0,0,0\r\n", false)
    .axes.count(2) == 1, "CRLF CSV");
}
void input_lifecycle() {
  using rig_plan::InputKind;
  rig_plan::InputGate gate;
  check(gate.feed("AR", true).kind == InputKind::None, "Fragmented ARM waits for newline");
  check(gate.feed("M\n", true).kind == InputKind::Arm, "ARM permits stationary initial-target streaming");
  check(gate.feed("G", true).kind == InputKind::None, "Fragmented GO waits for newline");
  check(gate.feed("O\n", true).kind == InputKind::Start, "GO after ARM starts planned clock");
  const auto lost = gate.eof();
  check(lost.kind == InputKind::Failure && lost.reason == "stdin_eof", "EOF after GO must neutralize and fail");
  check(gate.feed("GO\n", true).kind == InputKind::Failure, "No repeated GO retry");
  rig_plan::InputGate early;
  check(early.feed("ARM\n", false).kind == InputKind::Failure, "No arming before READY");
  rig_plan::InputGate unarmed;
  check(unarmed.feed("GO\n", true).kind == InputKind::Failure, "Discovery alone cannot start loading");
  rig_plan::InputGate abort;
  check(abort.feed("ARM\n", true).kind == InputKind::Arm, "ARM for abort test");
  check(abort.feed("AB", true).kind == InputKind::None, "Fragmented ABORT");
  const auto stopped = abort.feed("ORT\n", true);
  check(stopped.kind == InputKind::Abort && stopped.reason == "stdin_abort", "ABORT requests neutral termination");
  rig_plan::InputGate pending;
  check(pending.eof().kind == InputKind::Failure, "Pre-ARM EOF must not count as completion");
  check(pending.feed("ABORT\n", false).kind == InputKind::Abort, "Pre-ARM ABORT is accepted");
  rig_plan::InputGate batch;
  check(batch.feed("ARM\nGO\n", true).kind == InputKind::Failure, "Reject batched ARM/GO that skips observation");
  rig_plan::InputGate repeated;
  check(repeated.feed("ARM\n", true).kind == InputKind::Arm, "Initial ARM");
  check(repeated.feed("ARM\n", true).kind == InputKind::Failure, "No repeated ARM restart");
  rig_plan::InputGate invalid;
  check(invalid.feed("ENABLE\n", true).kind == InputKind::Failure, "No enable or alternate command language");
}

}  // namespace
int main() {
  try {
    parser_and_zoh();
    input_lifecycle();
    std::cout << assertions << " plan/input assertions passed\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
