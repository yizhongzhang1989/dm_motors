#include "contact_stream_gate.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

using contact_stream::Gate;
using contact_stream::Kind;
int checks = 0;
void check(bool value) {
  ++checks;
  if (!value) throw std::runtime_error("Gate check failed: " + std::to_string(checks));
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
  check(probes.feed("RELEASE 108\n", true, 108.).kind == Kind::Release);
  for (const auto &text : {"PROBE\n", "CHECK\n"}) {
    auto gate = running();
    check(gate.feed(text, true, 118.).kind == Kind::Failure);
  }
  Gate bad_check;
  check(bad_check.feed("CHECK\n", true, 98.).kind == Kind::Failure);
  Gate repeated_probe;
  check(repeated_probe.feed("PROBE\n", true, 98.).kind == Kind::Probe);
  check(repeated_probe.feed("PROBE\n", true, 98.).kind == Kind::Failure);
  Gate repeated_check;
  check(repeated_check.feed("PROBE\n", true, 98.).kind == Kind::Probe);
  check(repeated_check.feed("CHECK\n", true, 98.).kind == Kind::Check);
  check(repeated_check.feed("CHECK\n", true, 98.).kind == Kind::Failure);
  const std::string command = "RELEASE 118.125\n";
  for (size_t split = 0; split <= command.size(); ++split) {
    auto gate = running();
    const auto first = gate.feed(command.substr(0, split), true, 118.126);
    const auto event = split == command.size() ? first :
      gate.feed(command.substr(split), true, 118.127);
    check(event.kind == Kind::Release && event.trigger_time == 118.125);
    check(gate.feed(command, true, 118.128).kind == Kind::Failure);
  }
  auto bytes = running();
  for (size_t i = 0; i < command.size(); ++i)
    check(bytes.feed(command.substr(i, 1), true, 118.126).kind ==
          (i + 1 == command.size() ? Kind::Release : Kind::None));
  for (const auto &text : std::vector<std::string>{
      "RELEASE nan\n", "RELEASE inf\n", "RELEASE 1e2\n", "RELEASE -1\n",
      "RELEASE  118.125\n", "RELEASE 118.125 \n", "RELEASE 118.125x\n",
      "RELEASE .125\n", "RELEASE 118.\n", "RELEASE 118..125\n", "RELEASE \n",
      "RELEASE 118.125\nRELEASE 118.125\n", "RELEASE 118.125\nx",
      "GO\n", "ARM\n", "RELEASE 107.999\n", "RELEASE 125.9\n",
      "RELEASE 118.127\n", "RELEASE 118.120\n", std::string(129, '1')}) {
    auto gate = running();
    check(gate.feed(text, true, 118.126).kind == Kind::Failure);
  }
  for (const double now : {125.9, 126., std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::quiet_NaN(), 99.}) {
    auto gate = running();
    check(gate.feed("RELEASE 125.899\n", true, now).kind == Kind::Failure);
  }
  for (const auto &text : {"ARM\n", "GO\n", "RELEASE 118.125\n"}) {
    Gate gate;
    check(gate.feed(text, false, 118.126).kind == Kind::Failure);
  }
  auto missing = running(); check(missing.eof().kind == Kind::Failure);
  auto abort = running(); check(abort.feed("RELEASE 118.125\nABORT\n", true, 118.126).kind == Kind::Abort);
  auto early = running(); check(early.feed("RELEASE 108\n", true, 108.).kind == Kind::Release);
  auto late = running(); check(late.feed("RELEASE 125.899\n", true, 125.899).kind == Kind::Release);
  auto stale = running(); check(stale.feed("RELEASE 118.125\n", true, 118.1291).kind == Kind::Failure);
  auto no_bind = Gate{};
  check(no_bind.feed("ARM\n", true, 99.).kind == Kind::Arm);
  check(no_bind.feed("GO\n", true, 100.).kind == Kind::Start);
  check(no_bind.feed("RELEASE 118.125\n", true, 118.126).kind == Kind::Failure);
  for (int test = 0; test < 3; ++test) {
    auto gate = running(); bool threw = false;
    try { gate.bind_start(test == 0 ? 100. : test == 1 ? 99. : std::numeric_limits<double>::quiet_NaN()); }
    catch (const std::invalid_argument &) { threw = true; }
    check(threw);
  }
  std::cout << checks << " contact stream gate checks passed\n";
}
