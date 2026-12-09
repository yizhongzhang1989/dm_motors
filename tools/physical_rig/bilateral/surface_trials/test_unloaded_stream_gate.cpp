#include "unloaded_stream_gate.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

using unloaded_stream::Gate;
using unloaded_stream::Kind;
int checks = 0;
void check(bool value) {
  if (!value) throw std::runtime_error("Gate check failed: " + std::to_string(checks + 1));
  ++checks;
}
Gate running() {
  Gate gate;
  check(gate.feed("ARM\n", true, 99.).kind == Kind::Arm);
  check(gate.feed("GO\n", true, 100.).kind == Kind::Start);
  gate.bind_start(100.);
  return gate;
}
int main() {
  Gate probes;
  for (const char c : std::string("PROBE"))
    check(probes.feed(std::string(1, c), true, 98.).kind == Kind::None);
  check(probes.feed("\n", true, 98.).kind == Kind::Probe);
  for (const char c : std::string("CHECK"))
    check(probes.feed(std::string(1, c), true, 98.1).kind == Kind::None);
  check(probes.feed("\n", true, 98.1).kind == Kind::Check);
  check(probes.feed("ARM\n", true, 99.).kind == Kind::Arm);
  check(probes.feed("GO\n", true, 100.).kind == Kind::Start);
  probes.bind_start(100.);
  for (const double t : {100., 108., 118., 125.9, std::nextafter(126., 0.)})
    check(probes.tick(t).kind == Kind::None);
  auto end = probes.tick(126.);
  check(end.kind == Kind::Release && end.trigger_time == 126. && end.reason == "fixed_plan_end");
  check(probes.tick(126.).kind == Kind::Failure);
  for (const double t : {126., 126.001, 126.004}) {
    auto gate = running();
    auto event = gate.tick(t);
    check(event.kind == Kind::Release && event.trigger_time == 126.);
    check(gate.feed("ABORT\n", true, t).kind == Kind::Failure);
  }
  for (const double t : {std::nextafter(126.004, 127.), 127., -1., 99.,
                        std::numeric_limits<double>::quiet_NaN(),
                        std::numeric_limits<double>::infinity()}) {
    auto gate = running();
    check(gate.tick(t).kind == Kind::Failure);
    check(gate.tick(126.).kind == Kind::Failure);
  }
  for (const auto &command : std::vector<std::string>{
      "RELEASE 118\n", "RELEASE 126\n", "RELEASE 126.001\n", "R", "GO\n", "ARM\n",
      "PROBE\n", "CHECK\n", "ABORTx", "x\n", std::string(129, 'A')}) {
    auto gate = running();
    check(gate.feed(command, true, 126.).kind == Kind::Failure);
    check(gate.tick(126.).kind == Kind::Failure);
  }
  for (size_t split = 1; split < 6; ++split) {
    auto gate = running();
    check(gate.feed(std::string("ABORT\n").substr(0, split), true, 125.999).kind == Kind::None);
    check(gate.tick(126.).kind == Kind::Failure);
  }
  for (const double t : {100., 125.999, 126., 126.004}) {
    auto gate = running();
    check(gate.feed("ABORT\n", true, t).kind == Kind::Abort);
    check(gate.tick(t).kind == Kind::Failure);
  }
  for (const auto &command : {"PROBE\n", "CHECK\n", "ARM\n", "GO\n"}) {
    Gate gate;
    check(gate.feed(command, false, 1.).kind == Kind::Failure);
  }
  Gate no_bind;
  check(no_bind.feed("ARM\n", true, 99.).kind == Kind::Arm);
  check(no_bind.feed("GO\n", true, 100.).kind == Kind::Start);
  check(no_bind.tick(100.).kind == Kind::Failure);
  Gate bad_order;
  check(bad_order.feed("GO\n", true, 100.).kind == Kind::Failure);
  Gate multiple;
  check(multiple.feed("ARM\nGO\n", true, 100.).kind == Kind::Failure);
  Gate bad_check;
  check(bad_check.feed("CHECK\n", true, 100.).kind == Kind::Failure);
  for (int test = 0; test < 3; ++test) {
    auto gate = running(); bool threw = false;
    try { gate.bind_start(test == 0 ? 100. : test == 1 ? 99. : std::numeric_limits<double>::quiet_NaN()); }
    catch (const std::invalid_argument &) { threw = true; }
    check(threw);
  }
  auto missing = running(); check(missing.eof().kind == Kind::Failure);
  auto reversed = running();
  check(reversed.tick(101.).kind == Kind::None);
  check(reversed.feed("", true, 100.).kind == Kind::Failure);
  Gate delayed_binding;
  check(delayed_binding.feed("ARM\n", true, 99.).kind == Kind::Arm);
  check(delayed_binding.feed("GO\n", true, 100.).kind == Kind::Start);
  delayed_binding.bind_start(101.);
  check(delayed_binding.tick(100.).kind == Kind::Failure);
  std::cout << checks << " unloaded stream gate checks passed\n";
}
