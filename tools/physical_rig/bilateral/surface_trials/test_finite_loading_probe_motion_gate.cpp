#include "finite_loading_probe_motion_gate.hpp"
#include <cassert>
#include <iostream>
using Gate=surface_research::FiniteLoadingProbeMotionGate;
template<class F>void rejects(F f){bool bad=false;try{f();}catch(const std::invalid_argument&){bad=true;}assert(bad);}
int main(){
 const double v=100./4095.,p=5.*25./65535.;
 // C moving while A remains unresolved cannot switch off C position control.
 {Gate g;for(int i=0;i<400;++i){double t=1.5+i*.002;assert(!g.update(t,t,t,t,i+1,i+1,0,v,0,p).entered);}}
 // Require duration AND five distinct paired observations.
 {Gate g;for(int i=0;i<5;++i){double t=1.5+i*.002;auto r=g.update(t,t,t,t,i+1,i+1,-v,v,-p,p);assert(r.entered==(i==4));}}
 {Gate g;for(int i=0;i<6;++i){double t=1.5+i*.002;assert(!g.update(t,t,1.5,1.5,1,1,-v,v,-p,p).entered);}}
 // One lost direction resets the candidate window; then reacquire.
 {Gate g;for(int i=0;i<9;++i){double t=1.5+i*.002;auto r=g.update(t,t,t,t,i+1,i+1,i==3?0:-v,v,-p,p);assert(r.entered==(i==8));}}
 // Passing speed without sufficient resolved position progress is insufficient.
 {Gate g;for(int i=0;i<20;++i){double t=1.5+i*.002;assert(!g.update(t,t,t,t,i+1,i+1,-v,v,-p*.2,p).entered);}}
 {Gate g;g.update(2.,1.5,2.,2.,1,1,-v,v,-p,p);auto before=g;
  rejects([&]{g.update(2.002,1.502,1.98,2.002,2,2,-v,v,-p,p);});
  rejects([&]{g.update(2.,1.5,2.,2.,1,1,0,v,-p,p);});
  assert(g.update(2.002,1.502,2.002,2.002,2,2,-v,v,-p,p).distinct_pairs==before.update(2.002,1.502,2.002,2.002,2,2,-v,v,-p,p).distinct_pairs);
  g.withdraw();rejects([&]{g.update(2.004,1.504,2.004,2.004,3,3,-v,v,-p,p);});
 }
 // Skew outside 5ms denies permission while preserving the original source;
 // it clears a partial witness rather than granting or aborting it.
 {Gate g;g.update(2.,1.5,1.996,2.,1,1,-v,v,-p,p);
  auto r=g.update(2.002,1.502,1.996,2.002,1,2,-v,v,-p,p);
  assert(!r.eligible&&!r.entered&&r.distinct_pairs==0);
 }
 {Gate g;rejects([&]{g.update(5.,4.5,5.,5.,1,1,-v,v,-p,p);});}
 std::cout<<"finite C joint-motion permission: stationary-A rejection, distinct samples, persistence, reset, stale/skew, rollback PASS\n";
}
