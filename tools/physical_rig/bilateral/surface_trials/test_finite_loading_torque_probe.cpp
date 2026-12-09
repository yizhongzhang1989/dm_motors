#include "finite_loading_torque_probe.hpp"
#include <cassert>
#include <iostream>
#include <limits>
using Probe=surface_research::FiniteLoadingTorqueProbe;
template<class F> void rejects(F f){bool ok=false;try{f();}catch(const std::invalid_argument&){ok=true;}assert(ok);}
int main(){
 for(double entry:{-.4,0.,.3,.4}){
  Probe p;
  for(int i=0;i<12500;++i){
   const double e=1.+i*.002;auto x=p.update(e,e,entry);
   double expected=Probe::resting_ff;
   if(e<1.05)expected=(1.-(e-1.)/.05)*entry+(e-1.)/.05*.38;
   else if(e<1.2)expected=.38;
   else if(e<1.25)expected=(1.-(e-1.2)/.05)*.38+(e-1.2)/.05*Probe::resting_ff;
   assert(std::abs(x.torque-expected)<1e-12&&std::abs(x.torque)<=.4+1e-12&&x.entry_ff==entry);
  }
 }
 // Removing P while folding its measured contribution into FF preserves
 // the full native command at the same snapshot, in either motion direction.
 for(double velocity:{-.5,.5}){
  const double kp=164.*500/4095.,pd=10.,q=10.01,ff=.3;
  const double old=kp*(pd-q)+Probe::native_d*(Probe::native_v-velocity)+ff;
  Probe p;auto out=p.update(4.,1.,ff+kp*(pd-q));
  assert(std::abs(old-(out.torque+Probe::native_d*(Probe::native_v-velocity)))<1e-14);
 }
 Probe p;auto first=p.update(5.,1.,.2);assert(p.update(5.,1.,.2).torque==first.torque);
 auto before=p;
 rejects([&]{p.update(5.,1.001,.2);});rejects([&]{p.update(5.1,1.1,.2);});
 rejects([&]{p.update(5.002,1.002,.40001);});rejects([&]{p.update(5.002,26.,.2);});
 rejects([&]{p.update(5.002,1.002,std::numeric_limits<double>::quiet_NaN());});
 assert(p.update(5.002,1.002,.2).torque==before.update(5.002,1.002,.2).torque);
 Probe late;rejects([&]{late.update(5.,1.021,.2);});
 p.withdraw();rejects([&]{p.update(5.004,1.004,.2);});
 std::cout<<"finite C torque probe: analytic waveform, snapshot continuity, bounds, rollback and withdrawal PASS\n";
}
