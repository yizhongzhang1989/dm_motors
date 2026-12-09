#include "free_leader_velocity_reference32.hpp"
#include <cassert>
#include <cmath>
#include <limits>
#include <iostream>

using surface_research::FreeLeaderVelocityReference32;
static void close(double x, double y) { assert(std::abs(x-y)<1e-12); }
template<class F> void rejects(F f) {
  bool caught=false;
  try { f(); } catch(const std::exception&) { caught=true; }
  assert(caught);
}
int main() {
  FreeLeaderVelocityReference32 a,b;
  close(a.update(.2,0.),0.); close(b.update(.2,0.),0.);
  // Equal physical duration under irregular sampling gives the same step
  // response, including the prospectively declared 100 ms response.
  for(double t:{.001,.008,.009,.021,.054,.1}) a.update(.2,t);
  close(a.value(),b.update(.2,.1));
  close(a.value(),.2*(1.-std::exp(-.1/.032)));
  assert(a.value()>.95*.2 && a.value()<.2);
  const double prior=a.value();
  close(a.update(-.3,.1),prior); // duplicate time never integrates twice
  for(double t:{-.1,.099,std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::infinity()}) {
    rejects([&]{a.update(.2,t);}); close(a.value(),prior);
  }
  rejects([&]{a.update(std::numeric_limits<double>::quiet_NaN(),.11);});
  close(a.value(),prior);
  // Reversal stays inside the convex hull; stopping decays to zero without
  // changing sign. A reset removes all prior reference memory.
  close(a.update(-.2,.2),-.2+(prior+.2)*std::exp(-.1/.032));
  assert(a.value()>-.2 && a.value()<0.);
  const double reversed=a.value();
  close(a.update(0.,.36),reversed*std::exp(-.16/.032));
  assert(a.value()<0. && std::abs(a.value())<.0014);
  a.reset(); close(a.value(),0.); close(a.update(.4,10.),0.);
  close(a.update(.4,10.032),.4*(1.-std::exp(-1.)));
  // Candidate state can be discarded atomically after pair validation fails.
  const auto saved=a; auto pending=a; pending.update(-.4,10.064);
  close(a.value(),saved.value());
  std::cout << "{\"passed\":true,\"groups\":5,\"hardware_admission\":false}\n";
}
