#include "adaptive_loading_amplitude.hpp"
#include <cassert>
#include <iostream>
using F=surface_research::AdaptiveLoadingAmplitude;
int main(){
  F f;
  // Static effort, including the original preload ramp, cannot teach friction.
  for(int i=0;i<2000;++i){
    const double t=i*.002,base=std::min(1.,t)*F::initial;
    const auto r=f.update(t,t,t,4,9,0,.35,t,base);
    assert(!r.learning && r.amplitude==F::initial && r.requested==base);
  }
  f.reset();double previous=F::initial;F::Output r;
  for(int i=0;i<=1500;++i){
    const double t=i*.002,base=std::min(1.,t)*F::initial;
    r=f.update(t,t,t,4-.02*t,9+.02*t,0,.25,t,base);
    assert(std::abs(r.amplitude-previous)<=F::rate*.002+1e-14);
    if(t<=1.5)assert(r.amplitude==F::initial);
    previous=r.amplitude;
  }
  assert(r.learning && r.amplitude>.25 && r.amplitude<.27);
  const auto same=f.update(3,3,3,3.94,9.06,0,.25,3,F::initial);
  assert(same.amplitude==r.amplitude);
  bool rejected=false;
  try{f.update(3,3,3,3.94,9.06,0,.25,3.1,F::initial);}catch(const std::invalid_argument&){rejected=true;}
  assert(rejected && f.update(3,3,3,3.94,9.06,0,.25,3,F::initial).amplitude==r.amplitude);
  // One moving axis or same-sign motion cannot admit learning.
  for(int scenario=0;scenario<2;++scenario){
    F g;
    for(int i=0;i<2000;++i){
      const double t=i*.002;
      const auto x=g.update(t,t,t,4+(scenario?.02*t:0),9+.02*t,0,.35,t,std::min(1.,t)*F::initial);
      assert(!x.learning && x.amplitude==F::initial);
    }
  }
  // Actual opposing motion in the negative stroke learns the positive
  // magnitude from a negative resisting-torque estimate.
  F reverse;
  for(int i=0;i<=4000;++i){
    const double t=i*.002,q=t>5?t-5:0;
    const double base=t<5?F::initial:-F::initial;
    r=reverse.update(t,t,t,4+.02*q,9-.02*q,0,-.35,t,base);
  }
  assert(r.direction==-1 && r.learning && r.amplitude>.34 && r.requested<-.34);
  f.reset();
  for(int i=0;i<13000;++i){const double t=i*.002;r=f.update(t,t,t,4,9,0,.35,t,0);assert(r.amplitude==F::initial);}
  rejected=false;try{f.update(26,26,26,4,9,0,.35,26,0);}catch(const std::invalid_argument&){rejected=true;}
  assert(rejected);f.reset();assert(f.update(30,30,30,4,9,0,0,0,0).amplitude==F::initial);
  std::cout<<"Adaptive loading: exact static preload, observed-motion permission, causal/rate-bounded learning, reversal, invalid state, expiry and reset passed\n";
}
