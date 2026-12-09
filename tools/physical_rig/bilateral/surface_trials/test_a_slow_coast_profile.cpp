#include "a_damping_profile.hpp"
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>

void require(bool v) {if (!v) throw std::runtime_error("Slow-coast A profile assertion");}
int code(double torque) {return int((torque+10.)*4095./20.);}

int main(int argc, char **argv) {
  require(argc == 2);
  std::ifstream input(argv[1]);
  const auto good = rig_plan::parse(input);
  a_damping_stream::validate_plan(good);
  require(code(good.sample(1, .999).torque) == 2049);
  require(code(good.sample(1, 2.).torque) == 2049);
  require(code(good.sample(1, 25.699).torque) == 2049);
  require(code(good.sample(1, 25.982).torque) == 2049);
  require(code(good.sample(1, 25.984).torque) == 2049);
  require(code(good.sample(1, 31.499).torque) == 2049);
  const auto endpoint = good.sample(1, 31.5);
  require(endpoint.kp == 0 && endpoint.kd == 0 && endpoint.torque == 0);
  // Sample-and-hold must select the previous knot at arbitrary publish times.
  unsigned samples = 0;
  for (size_t i=0; i<15750; ++i) {
    const auto &k = good.axes.at(1).at(i);
    for (double offset : {0., .0001, .0019}) {
      const auto t = good.sample(1, k.time+offset);
      require(t.position == k.target.position && t.velocity == k.target.velocity &&
              t.kp == k.target.kp && t.kd == k.target.kd && t.torque == k.target.torque);
      ++samples;
    }
  }
  unsigned rejected = 0;
  for (int which=0; which<16; ++which) {
    auto bad = good;
    auto &knots = bad.axes.at(1);
    switch (which) {
      case 0: bad.duration = 32; break;
      case 1: bad.axes.emplace(3, knots); break;
      case 2: knots.front().target.position = 1; break;
      case 3: knots.front().target.velocity = .01; break;
      case 4: knots.front().target.kp = .1; break;
      case 5: knots.front().target.kd = (819.+.5)*5./4095.; break;
      case 6: knots.front().target.torque = 0; break;
      case 7: knots.back().target.torque += 20./4095.; break;
      case 8: knots.back().time = 32; break;
      case 9: knots.push_back(knots.back()); break;
      case 10: knots.erase(knots.begin()+501); break;
      case 11: knots.at(500).time += .0001; break;
      case 12: knots.at(12992).target.torque += 20./4095.; break;
      case 13: knots.at(1000).target.torque -= 20./4095.; break;
      case 14: knots.at(1000).target.kd = std::numeric_limits<double>::quiet_NaN(); break;
      case 15: knots.at(12850).target.position = std::numeric_limits<double>::infinity(); break;
    }
    bool caught = false;
    try {a_damping_stream::validate_plan(bad);} catch (const std::invalid_argument &) {caught = true;}
    require(caught); ++rejected;
  }
  // The parser's only nonzero ARM exception is the exact new baseline tuple.
  for (const auto &row : {"0,1,0,0,0,1,0.2", "0,3,0,0,0,0.5,0.01"}) {
    std::istringstream bad(std::string("time,axis,position,velocity,kp,kd,torque\n")+
                          row+"\n31.5,1,0,0,0,0,0\n");
    bool caught = false;
    try {rig_plan::parse(bad);} catch (const std::runtime_error &) {caught = true;}
    require(caught); ++rejected;
  }
  std::cout << "{\"completed\":true,\"negative_cases\":" << rejected
            << ",\"sample_and_hold_checks\":" << samples << "}\n";
}
