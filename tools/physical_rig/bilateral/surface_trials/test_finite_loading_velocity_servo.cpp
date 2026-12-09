#include "finite_loading_velocity_servo.hpp"
#include <cassert>
#include <iostream>
#include <limits>
using Servo=surface_research::FiniteLoadingVelocityServo;
template<class F> void rejects(F f){bool rejected=false;try{f();}catch(const std::invalid_argument&){rejected=true;}assert(rejected);}
int main(){
  Servo a,b;
  auto initial=a.update(10.,1.,.35,9.99,100.,101.);
  assert(initial.torque==.35 && initial.entry_ff==.35);
  assert(a.update(10.,1.,.35,9.99,100.,101.).torque==initial.torque);
  rejects([&]{a.update(10.,1.,.35,9.99,100.,102.);});
  rejects([&]{a.update(10.002,1.002,.35,9.98,100.,101.);});
  rejects([&]{a.update(10.002,1.002,.35,9.99,100.001,101.);});
  rejects([&]{a.update(9.999,1.002,.35,9.995,100.,101.);});
  rejects([&]{a.update(10.021,1.021,.35,10.02,100.,101.);});
  rejects([&]{a.update(10.002,1.002,.35,10.001,std::numeric_limits<double>::quiet_NaN(),101.);});
  // Invalid calls must leave state unchanged; equal measured/reference motion
  // has zero velocity error regardless of their absolute coordinate origins.
  b.update(10.,1.,.35,9.99,-3.,5.);
  for(int k=1;k<=1000;++k){
    const double t=k*.002,q=.03*t;
    auto x=a.update(10.+t,1.+t,.35,10.+t-.01,100.+q,101.+q);
    auto y=b.update(10.+t,1.+t,.35,10.+t-.01,-3.+q,5.+q);
    assert(std::abs(x.torque-.35)<1e-10 && std::abs(x.error)<1e-10);
    assert(std::abs(x.torque-y.torque)<1e-10);
  }
  // A stuck load cannot accumulate torque beyond the cap or its slew bound.
  // Reversing the reference must unwind without a stored saturated integral.
  Servo stuck;double last=stuck.update(0.,1.,.35,0.,0.,0.).torque;bool saturated=false,negative=false;
  for(int k=1;k<=5000;++k){
    const double t=k*.002,reference=t<=5.? .1*t : .5-.1*(t-5.);
    auto x=stuck.update(t,1.+t,last,t,0.,reference);
    assert(std::abs(x.torque)<=Servo::torque_limit+1e-12);
    assert(std::abs(x.torque-last)<=Servo::torque_rate*.002+1e-12);
    saturated|=x.torque==Servo::torque_limit;
    if(t>5. && t<7. && x.torque<0.)negative=true;
    last=x.torque;
  }
  assert(saturated && negative);
  // Quantized measurements above the reference speed must reduce drive.
  // Feeding slew-clipped proportional changes into the integral used to
  // increase the output to +0.598 despite a sustained negative speed error.
  Servo quantized;last=quantized.update(0.,1.,.1,0.,0.,0.).torque;
  double previous_integral=.1;
  for(int k=1;k<=2000;++k){
    const double t=.002*k,bin=25./65535.;
    auto x=quantized.update(t,1.+t,last,t,std::floor(.06*t/bin)*bin,std::floor(.02*t/bin)*bin);
    if(x.error<0.)assert(x.integral_state<=previous_integral);
    if(x.error>0.)assert(x.integral_state>=previous_integral);
    assert(std::abs(x.integral_state)<=Servo::torque_limit);
    previous_integral=x.integral_state;last=x.torque;
  }
  assert(last<0.);
  stuck.withdraw();rejects([&]{stuck.update(10.002,11.002,0.,10.002,0.,0.);});
  Servo missed;rejects([&]{missed.update(1.,1.021,0.,1.,0.,0.);});
  Servo excessive;rejects([&]{excessive.update(1.,1.,.401,1.,0.,0.);});
  std::cout<<"velocity servo chronology, withdrawal, offset invariance, saturation and reversal passed\n";
}
