#include "moving_unloaded_stream_gate.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

using moving_unloaded_stream::Gate;
using moving_unloaded_stream::Kind;
int checks=0;
void check(bool ok) {
  ++checks;
  if(!ok) throw std::runtime_error("Motion gate check " + std::to_string(checks));
}
Gate running() {
  Gate gate;
  check(gate.feed("PROBE\n",true,98.).kind==Kind::Probe);
  check(gate.feed("CHECK\n",true,98.1).kind==Kind::Check);
  check(gate.feed("ARM\n",true,99.).kind==Kind::Arm);
  check(gate.feed("GO\n",true,100.).kind==Kind::Start);
  gate.bind_start(100.);
  return gate;
}
int main() {
  const std::string command="RELEASE 123.625\n";
  for(size_t split=0;split<=command.size();++split) {
    auto gate=running();
    auto e=gate.feed(command.substr(0,split),true,123.626);
    if(split<command.size())e=gate.feed(command.substr(split),true,123.627);
    check(e.kind==Kind::Release && e.trigger_time==123.625 && e.reason=="moving_release");
    check(gate.tick(123.628).kind==Kind::Failure);
  }
  auto bytes=running();
  for(size_t i=0;i<command.size();++i)
    check(bytes.feed(command.substr(i,1),true,123.626).kind==(i+1==command.size()?Kind::Release:Kind::None));
  for(const auto& bad:std::vector<std::string>{
      "RELEASE nan\n","RELEASE inf\n","RELEASE 1e2\n","RELEASE -1\n",
      "RELEASE  123.625\n","RELEASE 123.625 \n","RELEASE 123.625x\n",
      "RELEASE .625\n","RELEASE 123.\n","RELEASE 123..625\n","RELEASE \n",
      "RELEASE 123.625\nRELEASE 123.625\n","RELEASE 123.625\nx",
      "GO\n","ARM\n","PROBE\n","CHECK\n","RELEASE 123.499\n",
      "RELEASE 125.9\n","RELEASE 123.627\n","RELEASE 123.620\n",std::string(129,'1')}) {
    auto gate=running();check(gate.feed(bad,true,123.626).kind==Kind::Failure);
  }
  auto early=running();check(early.feed("RELEASE 123.5\n",true,123.5).kind==Kind::Release);
  auto boundary=running();check(boundary.feed("RELEASE 125.899\n",true,125.902).kind==Kind::Release);
  auto stale=running();check(stale.feed("RELEASE 123.625\n",true,123.6291).kind==Kind::Failure);
  auto fallback=running();check(fallback.tick(125.999).kind==Kind::None);
  auto e=fallback.tick(126.);
  check(e.kind==Kind::Release && e.trigger_time==126. && e.reason=="no_motion_before_fixed_end");
  for(double t:{126.0041,99.,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
    auto gate=running();check(gate.tick(t).kind==Kind::Failure);
  }
  auto partial=running();check(partial.feed("RELEASE ",true,125.8).kind==Kind::None);
  check(partial.tick(126.).kind==Kind::Failure);
  auto abort=running();check(abort.feed("RELEASE 123.625\nABORT\n",true,123.626).kind==Kind::Abort);
  auto eof=running();check(eof.eof().kind==Kind::Failure);
  Gate unbound;
  check(unbound.feed("ARM\n",true,99.).kind==Kind::Arm);
  check(unbound.feed("GO\n",true,100.).kind==Kind::Start);
  check(unbound.tick(100.1).kind==Kind::Failure);
  std::cout<<checks<<" moving-unloaded stream checks passed\n";
}
