#include "native_start_gate.hpp"
#include <cassert>
#include <iostream>
using dm_motor_control::NativeStartGate;
int main() {
  constexpr uint64_t t=3796205469436081ULL;
  NativeStartGate gate;
  gate.begin(t);
  assert(!gate.ready(t));
  // Neither pre-task samples nor the enable response can arm motion.
  gate.observe(0,t-1);gate.observe(1,t-1);
  gate.observe(0,t+1000000);gate.observe(1,t+1000000);
  assert(!gate.ready(t+2000000));
  // The observed 4.447ms C enable-to-control gap restarts its streak.
  for(uint64_t dt:{3000000,5000000,7000000})gate.observe(0,t+dt);
  gate.observe(1,t+5447000);
  assert(!gate.ready(t+7500000));
  for(uint64_t dt:{7447000,9447000,11447000})gate.observe(1,t+dt);
  for(uint64_t dt:{9000000,11000000})gate.observe(0,t+dt);
  assert(gate.ready(t+12000000));
  // A readiness result cannot be obtained using future or stale samples.
  assert(!gate.ready(t+11400000));
  assert(!gate.ready(t+13000000));
  assert(!gate.ready(t+20000000));
  // Four milliseconds is a gap, not an accepted continuity boundary.
  gate.observe(0,t+15000000);gate.observe(1,t+13447000);
  assert(!gate.ready(t+15000001));
  // Repeated acquisition timestamps do not fabricate a sample count.
  gate.begin(t);for(int i=0;i<100;++i) {gate.observe(0,t+7000000);gate.observe(1,t+7000000);}
  assert(!gate.ready(t+8000000));
  // Each new task starts with no inherited continuity evidence.
  gate.begin(t+100000000);assert(!gate.ready(t+101000000));
  std::cout<<"startup gap, readiness, freshness, deadline, duplicate and reset checks passed\n";
}
