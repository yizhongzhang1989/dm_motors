#include "a_damping_profile.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace a_damping_stream;
void require(bool v) {if (!v) throw std::runtime_error("A profile assertion");}
int main(int argc, char **argv) {
  require(argc == 2);
  std::ifstream input(argv[1]);
  const auto good = rig_plan::parse(input);
  validate_plan(good);
  const auto t = good.axes.at(1).front().target;
  const int dc = int(t.kd * 4095 / 5), vc = int((t.velocity + 50) * 4095 / 100);
  const int fc = int((t.torque + 10) * 4095 / 20);
  require(dc == 819 && vc == 2047 && fc == 2050);
  require(std::abs(dc*5./4095*(vc*100./4095-50)+fc*20./4095-10)<1e-12);
  unsigned rejected = 0;
  for (int which = 0; which < 10; ++which) {
    auto bad = good;
    switch (which) {
      case 0: bad.duration = 32; break;
      case 1: bad.axes.emplace(3,bad.axes.at(1)); break;
      case 2: bad.axes.at(1).front().target.position = 1; break;
      case 3: bad.axes.at(1).front().target.velocity = .01; break;
      case 4: bad.axes.at(1).front().target.kp = .1; break;
      case 5: bad.axes.at(1).front().target.kd = 1; break;
      case 6: bad.axes.at(1).front().target.torque = 0; break;
      case 7: bad.axes.at(1).back().target.torque = 0; break;
      case 8: bad.axes.at(1).back().time = 32; break;
      case 9: bad.axes.at(1).push_back(bad.axes.at(1).back()); break;
    }
    bool caught = false;
    try {validate_plan(bad);} catch (const std::invalid_argument &) {caught = true;}
    require(caught);++rejected;
  }
  // The parser still rejects arbitrary initial effort; its sole nonzero ARM
  // exception is the exact bias-compensated A native damping tuple.
  std::istringstream bad("time,axis,position,velocity,kp,kd,torque\n0,1,0,0,0,1,0.2\n31.5,1,0,0,0,1,0.2\n");
  bool caught = false;
  try {rig_plan::parse(bad);} catch (const std::runtime_error &) {caught = true;}
  require(caught);++rejected;
  std::cout << "{\"completed\":true,\"negative_cases\":" << rejected << "}\n";
}
