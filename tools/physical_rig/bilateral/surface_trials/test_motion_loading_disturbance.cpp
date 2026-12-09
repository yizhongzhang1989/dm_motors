#include "motion_loading_disturbance.hpp"
#include <cassert>
#include <iostream>
using F=surface_research::MotionLoadingDisturbance;
int main(){
  F f;F::Output r;
  // Native zero FF has a negative half-code bias. It may enter the observed
  // effort but must not recursively change the output during planned rest.
  for(int i=0;i<=500;++i){
    r=f.update(i*.002,i*.002,i*.002,4,9,0,-10./4095.,false);
    assert(r.bounded==0);
  }
  assert(r.raw<-.0024);
  for(int i=501;i<=1000;++i)r=f.update(i*.002,i*.002,i*.002,4,9,0,.25,true);
  assert(r.bounded>.249);
  const double held=r.bounded;
  for(int i=1001;i<=1500;++i){
    r=f.update(i*.002,i*.002,i*.002,4,9,0,-.3,false);
    assert(r.bounded==held);
  }
  assert(r.raw<-.299); // Observation continues while compensation is held.
  bool rejected=false;
  try{f.update(3,3,3,4,9,0,-.3,true);}catch(const std::invalid_argument&){rejected=true;}
  assert(rejected && f.update(3,3,3,4,9,0,-.3,false).bounded==held);
  r=f.update(3.002,3.002,3.002,4,9,0,-.3,true);assert(r.bounded==r.raw && r.bounded<-.299);
  f.reset();r=f.update(4,4,4,4,9,.4,-.4,false);assert(r.raw==0 && r.bounded==0);
  for(int i=1;i<13000;++i){const double t=4+i*.002;f.update(t,t,t,4,9,0,.7,true);}
  rejected=false;try{f.update(30,30,30,4,9,0,.7,false);}catch(const std::invalid_argument&){rejected=true;}
  assert(rejected);f.reset();assert(f.update(31,31,31,4,9,0,0,false).bounded==0);
  std::cout<<"Motion loading: stationary bias containment, continued observation, held output, causal intent, expiry and reset passed\n";
}
