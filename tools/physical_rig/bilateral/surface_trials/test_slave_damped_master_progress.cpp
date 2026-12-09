#include <dm_motor_bilateral_control/bilateral.hpp>
#include <master_progress_hold.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;
using surface_research::MasterProgressHold;
void near(double a,double b,double e=1e-12){assert(std::abs(a-b)<e);}
template<class F> void rejects(F f){bool bad=false;try{f();}catch(const std::invalid_argument&){bad=true;}assert(bad);}

void state_tests(){
  MasterProgressHold h;
  near(h.update(0.,0.,1)[0],0.);
  // The triggering observation changes a future target, not the previous dt.
  near(h.update(.01,.003,1)[0],0.);assert(h.events()==1);near(h.last_event(),.01);
  for(int i=2;i<=31;++i)h.update(i*.01,.003,1);
  near(h.output(),.06*(1-std::exp(-10.)));
  for(int i=32;i<=34;++i)h.update(i*.01,.003,1);
  near(h.output(),.06*(1-std::exp(-10.))*std::exp(-1.));assert(h.events()==1);
  // Duplicate samples are idempotent; rejected samples must not mutate state.
  const auto before=h;
  near(h.update(.34,.003,1)[0],before.output());
  rejects([&]{h.update(.34,.004,1);}); rejects([&]{h.update(.33,.003,1);});
  rejects([&]{h.update(.361,.003,1);}); rejects([&]{h.update(.35,.003,-1);});
  for(double v:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()}){
    rejects([&]{h.update(v,.003,1);});rejects([&]{h.update(.35,v,1);});
  }
  for(int d:{-2,0,2})rejects([&]{h.update(.35,.003,d);});
  auto expected=before;near(h.update(.35,.003,1)[0],expected.update(.35,.003,1)[0]);
  assert(h.events()==expected.events());near(h.last_event(),expected.last_event());
  h.reset();assert(h.events()==0);near(h.update(50.,-334.,-1)[0],0.);
  rejects([&]{MasterProgressHold x;x.update(-1.,0.,1);});
  MasterProgressHold overflow;overflow.update(0.,-std::numeric_limits<double>::max(),1);
  rejects([&]{overflow.update(.01,std::numeric_limits<double>::max(),1);});assert(overflow.events()==0);
  // Rest, bounded jitter and arbitrarily accumulated slow drift do not trigger.
  MasterProgressHold rest,jitter,slow;
  for(int i=0;i<=1500;++i){const double t=i*.002;
    near(rest.update(t,7.,1)[0],0.);
    near(jitter.update(t,.0006*std::sin(20*3.141592653589793*t),1)[0],0.);
    near(slow.update(t,.001*t,1)[0],0.);
  }
  assert(rest.events()==0 && jitter.events()==0 && slow.events()==0);
  MasterProgressHold expired;expired.update(0.,0.,1);expired.update(.01,.003,1);
  for(int i=6;i<=500;++i)expired.update(i*.002,.003+.0006*std::sin(i*.2),1);
  assert(expired.events()==1);assert(std::abs(expired.output())<1e-10);
  // Mirrored motion/direction, bounded slew, forward motion and reversal.
  MasterProgressHold positive,mirror,opposite;
  double last=0.;
  for(int i=0;i<=1600;++i){const double t=i*.002;const double q=t<=1.?.02*t:t<=2.?.02*(2.-t):0.;
    const auto a=positive.update(t,q,1);const auto b=mirror.update(t,-q,1);const auto c=opposite.update(t,q,-1);
    near(a[1],0.);near(a[0],-b[0]);near(a[0],-c[0]);assert(std::abs(a[0])<=.06);
    assert(std::abs(a[0]-last)<=4*.002+1e-12);last=a[0];
    if(i==400)assert(a[0]>.059);if(i==900)assert(a[0]<-.059);
  }
  assert(std::abs(positive.output())<1e-10);
  std::cout<<"finite history, expiry, causal rise/decay, jitter, clock/reset and reversal checks passed\n";
}

int main(){
  state_tests();unsigned cases=0,encoded=0;
  for(double k:{20.,500.,1000.})for(double b:{.25,.4,.65,1.5})for(double d:{0.,.3,.35})
  for(int direction:{-1,1})for(double va:{-.2,0.,.2})for(double vb:{-.15,0.,.15}){
    Settings s;s.control_mode=ControlMode::DifferentialTorque;s.direction=direction;
    s.research_cross_velocity_only=true;s.research_progress_slave_damped=true;s.stiffness=k;s.local_damping=b;s.coupling_damping=d;
    std::array<Sample,2> samples{{{1.,.01,va,0.,1},{1.,0.,vb,0.,1}}};
    MasterProgressHold h;h.update(0.,0.,direction);
    const double q=vb>0?.003:vb<0?-.003:0.;std::array<double,2> extra{};
    for(int i=1;i<=12;++i)extra=h.update(i*.01,q,direction);
    auto desired=shared_reference_targets(samples,{0.,0.},s);desired[0].t+=extra[0];
    const auto gains=native_gains(s);near(gains.kp,0.);near(gains.kd,b+d);near(extra[1],0.);near(native_gains_for_axis(s,1).kd,b+d+.35);
    const double fa=-b*va-d*(va-direction*vb)+extra[0],fb=-(b+.35)*vb-d*(vb-direction*va);
    std::array<AxisLimits,2> limits{};
    for(int native_direction:{-1,1})for(double recovery:{0.,.25,1.})for(double budget:{0.,.3}){
      limits[1].direction=native_direction;s.max_torque=budget;
      const auto out=symmetric_targets(desired,samples,limits,s,recovery);
      for(size_t i=0;i<2;++i){near(out.targets[i].kd,native_gains_for_axis(s,i).kd*out.gain_scale);assert(std::isfinite(out.estimated_torque[i]));if(budget>0)assert(std::abs(out.estimated_torque[i])<=budget+1e-9);}
      near(out.friction_torque[0],extra[0]*recovery);near(out.friction_torque[1],0.);
      const double spring=.64*std::tanh(-k*.01/.64);
      near(out.raw_torque[0],spring+fa);near(out.raw_torque[1],-direction*spring+fb);++encoded;
    }
    ++cases;
  }
  Settings s;s.control_mode=ControlMode::DifferentialTorque;
  s.research_cross_velocity_only=true;s.research_progress_slave_damped=true;
  s.local_damping=.4;s.coupling_damping=.3;
  rejects([&]{native_gains_for_axis(s,2);});
  s.research_cross_velocity_only=false;rejects([&]{s.validate();});s.research_cross_velocity_only=true;
  for(auto mode:{ControlMode::Native,ControlMode::SharedReference}){s.control_mode=mode;rejects([&]{s.validate();});}
  s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::ALeadsB;rejects([&]{s.validate();});
  s.coupling_mode=CouplingMode::Bilateral;s.local_damping=4.5;rejects([&]{s.validate();});
  s.local_damping=.4;std::array<Sample,2> samples{};std::array<AxisLimits,2> limits{};
  limits[1].command.kd=.8;auto desired=shared_reference_targets(samples,{0.,0.},s);
  rejects([&]{symmetric_targets(desired,samples,limits,s,1.);});
  std::cout<<"seven invalid-axis/flags/modes/limits checks passed\n";
  std::cout<<cases<<" core cases, "<<encoded<<" encoded recovery/budget cases passed\n";
}
