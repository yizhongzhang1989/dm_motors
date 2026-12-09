#include "finite_loading_progress_gate.hpp"
#include <cassert>
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
using Gate=surface_research::FiniteLoadingProgressGate;
constexpr double bin=25./65535.;
void rejects(const std::function<void()>& f) {
  bool rejected=false;
  try { f(); } catch(const std::invalid_argument&) { rejected=true; }
  assert(rejected);
}
Gate::Output step(Gate& g,int i,double qa,double qc,double va=0.,double vc=0.) {
  const double t=2.+i*.002;
  return g.update(t,1.5+i*.002,t,t,i+1,i+1,va,vc,-8*bin,8*bin,qa,qc);
}
int main() {
  // Quantized, alternating starts qualify on measured progress, even when
  // the two instantaneous velocity estimates are never nonzero together.
  Gate g; Gate::Output o;
  for(int i=0;i<30;++i) {
    const double q=std::floor(i/4.)*bin;
    o=step(g,i,-q,q,i%2?-.073:0.,i%2?0.:.073);
    if(i<10) assert(!o.entered && !o.eligible);
  }
  assert(o.entered && o.distinct_pairs>=5 && o.span>=.008-1e-12);
  assert(o.entry_elapsed>=1.528-1e-12);
  const auto entry=o.entry_elapsed;
  o=step(g,30,0.,0.,.05,-.05);assert(o.entered && !o.eligible && o.entry_elapsed==entry);
  g.withdraw();rejects([&]{step(g,31,0,0);});

  // Historical 100ms displacement is insufficient when either arm is now
  // stationary, reversed, or has no full recent feedback window.
  for(int scenario=0;scenario<4;++scenario) {
    Gate no;
    for(int i=0;i<100;++i) {
      const double q=i*.0001;
      const auto r=step(no,i,scenario==0?0.:-q,scenario==1?0.:q,
                        scenario==2?.025:0.,scenario==3?-.025:0.);
      assert(!r.entered);
    }
  }
  Gate fresh;
  assert(!fresh.update(2.,1.5,2.,2.,1,1,-.1,.1,-8*bin,8*bin,-1,1).entered);
  const auto duplicate=fresh.update(2.,1.5,2.,2.,1,1,-.1,.1,-8*bin,8*bin,-1,1);
  assert(!duplicate.entered);
  rejects([&]{fresh.update(2.002,1.502,2.,2.,1,1,-.1,.1,-8*bin,8*bin,-2,1);});
  rejects([&]{fresh.update(2.002,1.502,2.,2.002,2,2,-.1,.1,-8*bin,8*bin,-1,1);});
  rejects([&]{fresh.update(2.021,1.521,2.021,2.021,2,2,-.1,.1,-8*bin,8*bin,-1,1);});
  // Above rejections leave the last accepted input/history intact.
  assert(!fresh.update(2.002,1.502,2.002,2.002,2,2,-.1,.1,-8*bin,8*bin,-1.0001,1.0001).entered);
  rejects([&]{fresh.update(2.004,4.5,2.004,2.004,3,3,0.,0.,0.,0.,-1,1);});
  rejects([&]{fresh.update(2.004,1.504,2.004,2.004,3,3,0.,0.,0.,0.,std::numeric_limits<double>::quiet_NaN(),1);});
  // Reusing unchanged feedback cannot count as distinct received pairs.
  Gate repeated;
  repeated.update(2.,1.5,2.,2.,1,1,0,0,-8*bin,8*bin,0,0);
  for(int i=1;i<=9;++i) assert(!repeated.update(2.+i*.002,1.5+i*.002,2.,2.,1,1,0,0,-8*bin,8*bin,0,0).entered);
  rejects([&]{repeated.update(2.021,1.521,2.,2.,1,1,0,0,-8*bin,8*bin,0,0);});
  std::cout<<"finite progress gate checks passed\n";
}
