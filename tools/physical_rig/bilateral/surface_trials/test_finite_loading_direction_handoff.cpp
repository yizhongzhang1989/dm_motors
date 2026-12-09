#include "finite_loading_velocity_servo.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using Servo=surface_research::FiniteLoadingVelocityServo;
int main(){
  Servo candidate(true),baseline;
  auto a=candidate.update(0.,1.,.3,0.,0.,0.);
  baseline.update(0.,1.,.3,0.,0.,0.);
  int reversals=0;double first_reverse=0.,last=a.torque;
  for(int k=1;k<=10000;++k){
    const double t=k*.002;
    const double q=t<4.? .02*t : t<10.? .08-.02*(t-4.) : t<18.? -.04+.02*(t-10.) : .12;
    const auto old=a;a=candidate.update(t,1.+t,last,t,0.,q);
    auto b=baseline.update(t,1.+t,last,t,0.,q);
    assert(std::abs(a.torque)<=.6 && std::abs(a.torque-last)<=.002+1e-12);
    assert(std::abs(a.integral_state)<=.6);
    if(a.reversal){
      ++reversals;if(reversals==1)first_reverse=t;
      assert(a.reference_direction*old.reference_direction==-1);
      assert(a.integral_before_handoff==old.integral_state);
      assert(a.integral_state*a.reference_direction>=0.);
      assert(std::abs(a.integral_state)<=std::abs(old.integral_state)+6.*std::abs(a.error)*.002+1e-12);
      const auto duplicate=candidate.update(t,1.+t,last,t,0.,q);
      assert(duplicate.torque==a.torque && duplicate.integral_state==a.integral_state);
    }
    // Before an actual reference reversal, enabling the policy is inert.
    if(reversals==0)assert(a.torque==b.torque && a.integral_state==b.integral_state);
    last=a.torque;
  }
  assert(reversals==2 && first_reverse>4.04 && first_reverse<4.2);
  candidate.withdraw();bool rejected=false;
  try{candidate.update(20.002,21.002,0.,20.002,0.,.12);}catch(const std::invalid_argument&){rejected=true;}
  assert(rejected);
  // Small reference jitter must not manufacture direction or handoffs.
  Servo jitter(true);last=jitter.update(0.,1.,.1,0.,0.,0.).torque;
  for(int k=1;k<=1000;++k){
    const double t=k*.002;auto x=jitter.update(t,1.+t,last,t,0.,k%2?1e-5:-1e-5);
    assert(x.reference_direction==0 && !x.reversal);last=x.torque;
  }
  std::cout<<"direction dwell, no-chatter, bounded integral handoff and torque slew passed\n";
}
