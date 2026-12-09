#include "finite_loading_disturbance.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using F=surface_research::FiniteLoadingDisturbance;
int main() {
  F f;auto r=f.update(0,0,0,4,9,.03,.23);
  assert(r.raw==0);
  for(int i=1;i<=1000;++i) {
    const double t=i*.002;
    r=f.update(t,t,t,4,9,.03,.23);
    const double x=t/F::tau;
    assert(std::abs(r.raw-.2*(1-(1+x)*std::exp(-x)))<1e-13);
  }
  // Causal constant-drive filter: a new drive has no immediate effect.
  const auto prior=r; r=f.update(2.002,2.002,2.002,4,9,-.4,.4);
  assert(std::abs(r.raw-prior.raw)<1e-8);
  for(int i=1002;i<=2000;++i)r=f.update(i*.002,i*.002,i*.002,4,9,-.4,.4);
  assert(r.bounded==F::cap);
  F mirror,translated,cancel;
  for(int i=0;i<=1500;++i) {
    const double t=i*.002,q=.003*std::sin(t*2),u=.03*std::cos(t*3);
    const auto a=mirror.update(t,t,t,q,-q,-u,u);
    const auto b=translated.update(t,t,t,-q+100,q-50,u,-u);
    const auto c=cancel.update(t,t,t,0,0,u,u);
    assert(std::abs(a.raw+b.raw)<1e-12 && c.raw==0);
  }
  // A known constant acceleration plus constant opposing effort. No
  // differentiator samples or internal plant states are supplied.
  for(const double accel:{-.1,0.,.1}) {
    F a;
    for(int i=0;i<=20000;++i) {
      const double t=i*.0001,qa=.5*accel*t*t,qc=-.5*accel*t*t;
      r=a.update(t,t,t,qa,qc,F::inertia_a*accel-.12,-F::inertia_c*accel+.10);
    }
    assert(std::abs(r.raw-.22)<1e-5);
  }
  r=f.update(4,4,4,4,9,-.4,.4);
  auto reject=[&](double t,double sa,double sc,double qa,double qc,double ua,double uc) {
    bool failed=false;try{f.update(t,sa,sc,qa,qc,ua,uc);}catch(const std::invalid_argument&){failed=true;}
    assert(failed);assert(f.update(4,4,4,4,9,-.4,.4).raw==r.raw);
  };
  reject(4.1,4.1,4.1,4,9,-.4,.4);reject(4.002,4.003,4.002,4,9,-.4,.4);
  reject(4.002,4,4,4.01,9,-.4,.4);reject(4.002,3.99,4.002,4,9,-.4,.4);
  reject(4,4,4,4,9,-.3,.4);reject(4.002,4.002,4.002,4,9,.81,0);
  reject(4.002,4.002,4.002,4,std::numeric_limits<double>::quiet_NaN(),0,0);
  f.reset();for(int i=0;i<13000;++i)f.update(i*.002,i*.002,i*.002,4,9,0,0);
  bool expired=false;try{f.update(26,26,26,4,9,0,0);}catch(const std::invalid_argument&){expired=true;}
  assert(expired);f.reset();assert(f.update(27,27,27,4,9,.1,-.1).raw==0);
  std::cout<<"Finite loading observer: analytic step, acceleration, mirror, translation, coupling cancellation, causality, bounds, expiry and invalid-state checks passed\n";
}
