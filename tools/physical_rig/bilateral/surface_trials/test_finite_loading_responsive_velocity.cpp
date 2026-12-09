#include "finite_loading_velocity_servo.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using Servo=surface_research::FiniteLoadingVelocityServo;
template<class F> void rejects(F f){bool caught=false;try{f();}catch(const std::invalid_argument&){caught=true;}assert(caught);}
int main(){
  constexpr double bin=25./65535.;
  // A position step has the analytical first-order derivative response. The
  // new sample affects this output, never the preceding held interval.
  for(bool responsive:{false,true}) {
    Servo s(true,true,responsive);const double tau=responsive?.020:.100;
    s.update(0.,1.,.35,0.,0.,0.);
    for(int k=1;k<=100;++k) {
      const double t=.002*k;
      auto x=s.update(t,1.+t,.35,t,bin,0.);
      assert(std::abs(x.measured_velocity-bin/tau*std::exp(-(.002*(k-1))/tau))<1e-14);
      assert(x.reference_velocity==0. && x.integral_state<=.35);
    }
    s.withdraw();rejects([&]{s.update(.202,1.202,0.,.202,bin,0.);});
  }
  // Fault rejection must not mutate filter, direction, integral or output.
  Servo reference(true,true,true),faulted(true,true,true);
  reference.update(10.,1.,.3,10.,0.,0.);faulted.update(10.,1.,.3,10.,0.,0.);
  rejects([&]{faulted.update(10.021,1.021,.3,10.021,0.,0.);});
  rejects([&]{faulted.update(10.002,1.002,.3,9.99,bin,0.);});
  rejects([&]{faulted.update(10.002,1.002,.3,10.002,std::numeric_limits<double>::infinity(),0.);});
  double previous=.3,integral=.3;bool crossed=false,reversal=false;
  for(int k=1;k<=4000;++k) {
    const double t=.002*k;
    const double q=std::floor(.04*t/bin)*bin;
    const double r=std::floor((t<3.? .02*t : .06-.02*(t-3.))/bin)*bin;
    auto a=reference.update(10.+t,1.+t,.3,10.+t,q,r);
    auto b=faulted.update(10.+t,1.+t,.3,10.+t,q,r);
    assert(a.torque==b.torque && a.measured_velocity==b.measured_velocity && a.integral_state==b.integral_state);
    auto same=faulted.update(10.+t,1.+t,.3,10.+t,q,r);assert(same.torque==b.torque);
    if(!a.reversal && a.error<0.)assert(a.integral_state<=integral);
    assert(std::abs(a.torque)<=.6 && std::abs(a.integral_state)<=.6);
    // Exact slew reachability includes spending time reaching zero first.
    const double removed=std::max(0.,std::abs(previous)-5.*.002);
    const double reverse=std::max(0.,.002-std::abs(previous)/5.);
    double lo=previous-.002,hi=previous+.002;
    if(previous>0.)lo=removed-reverse;
    if(previous<0.)hi=-removed+reverse;
    assert(a.torque>=lo-1e-12 && a.torque<=hi+1e-12);
    crossed|=a.torque<0.;reversal|=a.reversal;previous=a.torque;integral=a.integral_state;
  }
  assert(crossed && reversal);
  std::cout<<"20 ms analytical response, chronology rollback, quantization, slew and withdrawal passed\n";
}
