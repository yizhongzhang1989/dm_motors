#include "native_mit_identification.hpp"
#include <iostream>
#include <stdexcept>

using native_mit_identification::Policy;
using native_mit_adaptive::bin;
using native_mit_adaptive::Track;
using native_mit_adaptive::Withdraw;
using native_mit_adaptive::Failed;
using native_mit_adaptive::Pulse;
using native_mit_adaptive::Recover;
using native_mit_adaptive::Stop;
void check(bool condition) { if (!condition) throw std::runtime_error("Identification assertion failed"); }
template<class F> void rejected(F f) {
  bool caught=false; try { f(); } catch (const std::invalid_argument &) { caught=true; }
  check(caught);
}
void sample(Policy &p, double t, double cq=0, double cv=0) {
  p.observe_axis(true,t,0,0); p.observe_axis(false,t,cq,cv);
}
int main() {
  Policy p(1); int pulses=0; double peak=0; int first_neutral=-1,stop=-1;
  for(int tick=0;tick<401;++tick) {
    const double t=1+tick*.002;sample(p,t);const auto d=p.at(tick,t);
    check(d.phase!=Track && d.phase!=Withdraw && d.phase!=Failed);
    const int ff=Policy::baseline_ff(d.damping_code)-int(std::floor(d.force*4095/20+.5));
    check(ff<=Policy::baseline_ff(d.damping_code) && ff>=1977);
    peak=std::max(peak,d.force);
    if(d.phase==Pulse) {
      ++pulses;check(tick>=25 && tick<195 && d.damping_code==491);
      const int k=tick-25;check(std::abs(d.force-(.02+.01*(k/5))*(k%5? .3:1))<1e-12);
    }
    if(tick>=195)check(d.force==0);
    if(d.damping_code==164 && first_neutral<0)first_neutral=tick;
    if(d.phase==Stop && stop<0)stop=tick;
  }
  check(pulses==170 && std::abs(peak-.35)<1e-12);
  check(first_neutral>=215 && first_neutral<=216 && stop>=369 && stop<=370);
  check((stop-first_neutral)*.002>=.304);
  // Every acquired sample counts: an excursion followed by a quiet sample
  // within the same decision interval must still terminate loading.
  for(bool speed:{false,true}) {
    Policy q(1);sample(q,1);q.at(0,1);
    q.observe_axis(false,1.001,speed?0:4*bin,speed?-200./4095.:0);
    sample(q,1.002);auto d=q.at(1,1.002);check(d.phase==Recover && d.force==0);
    for(int tick=2;tick<201;++tick) {sample(q,1+tick*.002);check(q.at(tick,1+tick*.002).force==0);}
    check(q.phase()==Stop);
  }
  rejected([] {Policy q(NAN);});
  rejected([] {Policy q(1);q.at(0,1);});
  rejected([] {Policy q(1);sample(q,1);q.at(1,1);});
  rejected([] {Policy q(1);sample(q,1);q.at(0,1.005);});
  rejected([] {Policy q(1);sample(q,1);sample(q,1);});
  rejected([] {Policy q(1);sample(q,1);sample(q,1.005);});
  rejected([] {Policy q(1);sample(q,1);q.at(0,.999);});
  rejected([] {Policy q(1);q.observe_axis(true,1,0,NAN);});
  rejected([] {Policy q(1);sample(q,1.001);q.at(0,1);});
  std::cout<<"Finite waveform, early-stop latch, neutral dwell, and input/deadline checks passed\n";
}
