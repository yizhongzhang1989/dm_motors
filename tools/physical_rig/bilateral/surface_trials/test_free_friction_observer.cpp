#include <free_friction_observer.hpp>
#include <cassert>
#include <iostream>
using F=surface_research::FreeFrictionObserver;
void near(double a,double b,double e=1e-10){assert(std::abs(a-b)<e);}
template<class C>void rejects(C c){bool caught=false;try{c();}catch(const std::invalid_argument&){caught=true;}assert(caught);}
int main(){
  // Analytic constant-acceleration plant, with independent continuous sensor
  // responses. At steady ramp the momentum residual is the constant friction.
  unsigned cases=0;
  for(double acceleration:{-.2,0.,.2})for(double friction:{-.12,0.,.12}) {
    F f;double output=0.;
    for(int n=0;n<=2000;++n){
      const double t=n*.002,tv=std::max(0.,t-F::velocity_delay),tt=std::max(0.,t-F::torque_delay);
      const double v=acceleration*(tv-F::velocity_tau*(-std::expm1(-tv/F::velocity_tau)));
      const double tau=(F::inertia*acceleration+friction)*(-std::expm1(-tt/F::torque_tau));
      const auto step=f.update(t,v,tau,true);output=step.filtered_estimate;
      near(f.update(t,v,tau,true).filtered_estimate,output);
    }
    near(output,friction,1e-9);++cases;
  }
  F positive,negative;
  for(int n=0;n<=2000;++n){
    const double t=n*.002,v=.1*std::sin(7*t),tau=.2*std::cos(3*t);
    auto a=positive.update(t,v,tau,true),b=negative.update(t,-v,-tau,true);
    near(a.raw_estimate,-b.raw_estimate);near(a.filtered_estimate,-b.filtered_estimate);
    assert(std::abs(a.filtered_estimate)<=F::cap+1e-12);
  }
  F capped;
  for(int n=0;n<=1000;++n)capped.update(n*.002,0,.8,true);
  near(capped.estimate(),.3,1e-10);
  const double old=capped.estimate();
  auto contact=capped.update(2.002,1.,-5.,false);
  near(contact.raw_estimate,0);near(contact.matched_torque,0);
  near(contact.filtered_estimate,old*std::exp(-.002/F::output_tau));
  for(int n=2;n<=501;++n)capped.update(2.+n*.002,1.,-5.,false);
  assert(capped.estimate()<1e-12);
  auto reenter=capped.update(3.004,0,.2,true);
  near(reenter.raw_estimate,0); // No stored contact load enters a new free interval.
  const double time=capped.time(),estimate=capped.estimate();
  rejects([&]{capped.update(time,0,.3,true);});
  rejects([&]{capped.update(time,0,.2,false);});
  rejects([&]{capped.update(time-.001,0,0,true);});
  rejects([&]{capped.update(time+.021,0,0,true);});
  rejects([&]{capped.update(time+.002,NAN,0,true);});
  rejects([&]{capped.update(time+.002,0,11,true);});
  near(capped.time(),time);near(capped.estimate(),estimate);
  capped.reset();near(capped.update(20.,0,0,true).filtered_estimate,0);
  std::cout<<cases<<" analytic accelerating/friction plants; mirror, cap, duplicate, contact isolation, invalid-state and STOP reset passed\n";
}
