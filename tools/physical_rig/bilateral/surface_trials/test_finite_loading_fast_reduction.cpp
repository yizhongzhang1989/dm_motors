#include "finite_loading_velocity_servo.hpp"
#include <cassert>
#include <iostream>
using Servo=surface_research::FiniteLoadingVelocityServo;
void near(double a,double b){assert(std::abs(a-b)<1e-12);}
template<class F> void rejects(F f){bool caught=false;try{f();}catch(const std::invalid_argument&){caught=true;}assert(caught);}
int main(){
  // A large measured speed requests removal of existing drive. Exercise both
  // signs, a partial decay, arrival at zero, and crossing within one interval.
  for(double sign:{-1.,1.})for(double seed:{.05,.01,.001,0.}) {
    Servo fast(false,true),old;
    fast.update(0.,1.,sign*seed,0.,0.,0.);
    old.update(0.,1.,sign*seed,0.,0.,0.);
    auto a=fast.update(.002,1.002,sign*seed,.002,sign*.1,0.);
    auto b=old.update(.002,1.002,sign*seed,.002,sign*.1,0.);
    const double expected=seed==.05 ? .04 : seed==.01 ? 0. : seed==.001 ? -.0018 : -.002;
    near(a.torque,sign*expected);near(b.torque,sign*(seed-.002));
    near(a.integral_state,b.integral_state);
    auto duplicate=fast.update(.002,1.002,sign*seed,.002,sign*.1,0.);
    assert(duplicate.torque==a.torque);
    rejects([&]{fast.update(.002,1.002,sign*seed,.002,sign*.1,.001);});
    rejects([&]{fast.update(.004,1.004,sign*seed,.002,sign*.2,0.);});
    near(fast.update(.002,1.002,sign*seed,.002,sign*.1,0.).torque,a.torque);
    fast.withdraw();rejects([&]{fast.update(.004,1.004,0.,.004,0.,0.);});
  }
  // Same measurements must give identical filters, direction decisions and
  // integral, regardless of output slew. Include quantization and reversals.
  Servo fast(true,true),old(true),mirror(true,true);
  auto a=fast.update(0.,1.,.1,0.,0.,0.);
  old.update(0.,1.,.1,0.,0.,0.);mirror.update(0.,1.,-.1,0.,0.,0.);
  int differences=0,reversals=0;
  for(int k=1;k<=10000;++k){
    const double t=k*.002,bin=25./65535.;
    const double reference=t<4.? .02*t : t<12.? .08-.02*(t-4.) : -.08+.02*(t-12.);
    const double measured=std::round((reference+.006*std::sin(18.*t))/bin)*bin;
    const double previous=a.torque;
    a=fast.update(t,1.+t,.1,t,measured,reference);
    auto b=old.update(t,1.+t,.1,t,measured,reference);
    auto c=mirror.update(t,1.+t,-.1,t,-measured,-reference);
    assert(a.integral_state==b.integral_state && a.error==b.error && a.unlimited==b.unlimited);
    assert(a.reference_direction==b.reference_direction && a.reversal==b.reversal);
    near(a.torque,-c.torque);near(a.integral_state,-c.integral_state);
    assert(std::abs(a.torque)<=.6 && std::abs(a.integral_state)<=.6);
    const double increase=std::max(0.,std::abs(a.torque)-std::abs(previous));
    assert(increase<=.002+1e-12);
    assert(std::abs(a.torque-previous)<=.010+1e-12);
    if(a.torque*previous<0.)assert(std::abs(a.torque)<=.002+1e-12);
    differences+=a.torque!=b.torque;reversals+=a.reversal;
  }
  assert(differences>100 && reversals==2);
  std::cout<<"fast removal, slow reverse buildup, unchanged integral, sign symmetry and withdrawal passed\n";
}
