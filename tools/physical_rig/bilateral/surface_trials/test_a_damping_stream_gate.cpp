#include "a_damping_stream_gate.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace a_damping_stream;
void require(bool v) {if (!v) throw std::runtime_error("A damping gate assertion");}
Gate running() {
  Gate g;
  require(g.feed("PROBE\n", true, 1).kind == Kind::Probe);
  require(g.feed("CHECK\n", true, 2).kind == Kind::Check);
  require(g.feed("ARM\n", true, 3).kind == Kind::Arm);
  require(g.feed("GO\n", true, 4).kind == Kind::Start);
  g.bind_start(4);
  return g;
}
int main() {
  unsigned cases = 0;
  {auto g = running();require(g.tick(30.).kind == Kind::None);
    require(g.tick(35.499).kind == Kind::None);
    require(g.tick(35.5).kind == Kind::Failure);++cases;}
  {auto g = running();auto e = g.feed("A_OFF 35.2\n", true, 35.201);
    require(e.kind == Kind::Release && e.trigger_time == 35.2);
    require(g.feed("A_OFF 35.2\n", true, 35.202).kind == Kind::Failure);++cases;}
  for (const auto &token : {"nan", "inf", "-inf", "1e309", "35.2x", " 35.2", "0x23.2",
       "35.202", "35.0", "34.999", "35.2 35.2", "", "++35.2"}) {
    auto g = running();require(g.feed(std::string("A_OFF ") + token + "\n", true, 35.201).kind == Kind::Failure);++cases;
  }
  {auto g = running();require(g.feed("A_OFF 35.2\nGO\n", true, 35.201).kind == Kind::Failure);++cases;}
  {auto g = running();require(g.feed("A_OFF 35.2\nx", true, 35.201).kind == Kind::Failure);++cases;}
  {auto g = running();require(g.feed("A_OFF 35.", true, 35.201).kind == Kind::None);
    require(g.feed("2\n", true, 35.202).kind == Kind::Release);++cases;}
  {auto g = running();require(g.feed("A_OFF ", true, 35.49).kind == Kind::None);
    require(g.tick(35.5).kind == Kind::Failure);++cases;}
  {auto g = running();require(g.feed("A_OFF 35.5\n", true, 35.5).kind == Kind::Failure);++cases;}
  {auto g = running();require(g.feed("A_OFF 35.2\n", false, 35.201).kind == Kind::Failure);++cases;}
  {auto g = running();require(g.feed("ABORT\n", true, 5).kind == Kind::Abort);++cases;}
  {auto g = running();require(g.eof().kind == Kind::Failure);++cases;}
  {auto g = running();require(g.tick(std::numeric_limits<double>::quiet_NaN()).kind == Kind::Failure);++cases;}
  {auto g = running();require(g.tick(3).kind == Kind::Failure);++cases;}
  {auto g = running();require(g.feed(std::string(129,'x'), true, 5).kind == Kind::Failure);++cases;}
  for (auto line : {"ARM\n", "CHECK\n", "GO\n", "A_OFF 35.2\n"}) {
    Gate g;require(g.feed(line, true, 1).kind == Kind::Failure);++cases;
  }
  std::cout << "{\"completed\":true,\"cases\":" << cases << "}\n";
}
