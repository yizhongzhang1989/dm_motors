// Model-only test: compile against the pinned 0.10 Nm finite-progress source copy.
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <narrow_slave_assist_gate.hpp>
#include <slave_progress_hold.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;
using surface_research::SlaveProgressHold;
void near(double a,double b,double e=1e-12){assert(std::abs(a-b)<e);}
template<class F> void rejects(F f){bool bad=false;try{f();}catch(const std::invalid_argument&){bad=true;}assert(bad);}

void state_tests(){
  SlaveProgressHold h;
  near(h.update(0.,0.,1)[1],0.);
  // The triggering observation changes a future target, not the previous dt.
  near(h.update(.01,.003,1)[1],0.);assert(h.events()==1);near(h.last_event(),.01);
  for(int i=2;i<=31;++i)h.update(i*.01,.003,1);
  near(h.output(),.10*(1-std::exp(-10.)));
  for(int i=32;i<=34;++i)h.update(i*.01,.003,1);
  near(h.output(),.10*(1-std::exp(-10.))*std::exp(-1.));assert(h.events()==1);
  // Duplicate samples are idempotent; rejected samples must not mutate state.
  const auto before=h;
  near(h.update(.34,.003,1)[1],before.output());
  rejects([&]{h.update(.34,.004,1);}); rejects([&]{h.update(.33,.003,1);});
  rejects([&]{h.update(.361,.003,1);}); rejects([&]{h.update(.35,.003,-1);});
  for(double v:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()}){
    rejects([&]{h.update(v,.003,1);});rejects([&]{h.update(.35,v,1);});
  }
  for(int d:{-2,0,2})rejects([&]{h.update(.35,.003,d);});
  auto expected=before;near(h.update(.35,.003,1)[1],expected.update(.35,.003,1)[1]);
  assert(h.events()==expected.events());near(h.last_event(),expected.last_event());
  h.reset();assert(h.events()==0);near(h.update(50.,-334.,-1)[1],0.);
  rejects([&]{SlaveProgressHold x;x.update(-1.,0.,1);});
  SlaveProgressHold overflow;overflow.update(0.,-std::numeric_limits<double>::max(),1);
  rejects([&]{overflow.update(.01,std::numeric_limits<double>::max(),1);});assert(overflow.events()==0);
  // Rest, bounded jitter and arbitrarily accumulated slow drift do not trigger.
  SlaveProgressHold rest,jitter,slow;
  for(int i=0;i<=1500;++i){const double t=i*.002;
    near(rest.update(t,7.,1)[1],0.);
    near(jitter.update(t,.0006*std::sin(20*3.141592653589793*t),1)[1],0.);
    near(slow.update(t,.001*t,1)[1],0.);
  }
  assert(rest.events()==0 && jitter.events()==0 && slow.events()==0);
  SlaveProgressHold expired;expired.update(0.,0.,1);expired.update(.01,.003,1);
  for(int i=6;i<=500;++i)expired.update(i*.002,.003+.0006*std::sin(i*.2),1);
  assert(expired.events()==1);assert(std::abs(expired.output())<1e-10);
  // Mirrored motion/direction, bounded slew, forward motion and reversal.
  SlaveProgressHold positive,mirror,opposite;
  double last=0.;
  for(int i=0;i<=1600;++i){const double t=i*.002;const double q=t<=1.?.02*t:t<=2.?.02*(2.-t):0.;
    const auto a=positive.update(t,q,1);const auto b=mirror.update(t,-q,1);const auto c=opposite.update(t,q,-1);
    near(a[0],0.);near(a[1],-b[1]);near(a[1],-c[1]);assert(std::abs(a[1])<=.10);
    assert(std::abs(a[1]-last)<=(2*.10/.030)*.002+1e-12);last=a[1];
    if(i==400)assert(a[1]>.099);if(i==900)assert(a[1]<-.099);
  }
  assert(std::abs(positive.output())<1e-10);
  std::cout<<"finite history, expiry, causal rise/decay, jitter, clock/reset and reversal checks passed\n";
}

int main(){
  static_assert(surface_research::MasterProgressHold::limit==.10);
  // The new continuous gate has a larger near-zero slope, not a larger cap.
  const auto small=surface_research::narrow_slave_assist_gate(.10,1e-8);
  near(small[1]/1e-8,5.,1e-10);
  const auto aligned=surface_research::narrow_slave_assist_gate(.10,.01);
  assert(aligned[1]>.01 && aligned[1]<.10); // Old |assist|<=|spring| does not apply.
  for(double spring:{-.02,-.01,0.,.01,.02}) {
    const auto left=surface_research::narrow_slave_assist_gate(.10,spring-1e-8);
    const auto right=surface_research::narrow_slave_assist_gate(.10,spring+1e-8);
    assert(right[1]>=left[1] && right[1]-left[1]<=1e-7+1e-14);
  }
  state_tests();unsigned gate_cases=0;
  for(double p:{-.10,-.03,-.001,0.,.001,.03,.10})
  for(double spring:{-.64,-.1,-.10,-.001,0.,.001,.10,.1,.64}) {
    const auto y=surface_research::narrow_slave_assist_gate(p,spring);
    near(y[0],0.);near(y[1],-surface_research::narrow_slave_assist_gate(-p,-spring)[1]);
    assert(std::abs(y[1])<=std::abs(p)+1e-12 && std::abs(y[1])<=5*std::abs(spring)+1e-12);
    assert(y[1]*spring>=0.);if(p*spring<=0.)near(y[1],0.);++gate_cases;
  }
  for(double invalid:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity(),-.641,.641}) {
    rejects([&]{surface_research::narrow_slave_assist_gate(.03,invalid);});
    rejects([&]{surface_research::narrow_slave_assist_gate(invalid,.1);});
  }
  for(double invalid:{-.100001,.100001})rejects([&]{surface_research::narrow_slave_assist_gate(invalid,.1);});
  std::cout<<gate_cases<<" spring gate sign/mirror/zero/bound cases and invalid checks passed\n";
  unsigned cases=0,encoded=0;
  for(double k:{20.,500.,1000.})for(double b:{.25,.4,.65,1.5})for(double d:{0.,.3,.35})
  for(int direction:{-1,1})for(double va:{-.2,0.,.2})for(double vb:{-.15,0.,.15}){
    Settings s;s.control_mode=ControlMode::DifferentialTorque;s.direction=direction;
    s.research_margin_064=true;s.stiffness=k;s.local_damping=b;s.coupling_damping=d;
    std::array<Sample,2> samples{{{1.,.01,va,0.,1},{1.,0.,vb,0.,1}}};
    SlaveProgressHold h;h.update(0.,0.,direction);
    const double q=va>0?.003:va<0?-.003:0.;std::array<double,2> extra{};
    for(int i=1;i<=12;++i)extra=h.update(i*.01,q,direction);
    auto desired=shared_reference_targets(samples,{0.,0.},s);
    std::array<AxisLimits,2> baseline_limits{};
    const auto base=symmetric_targets(desired,samples,baseline_limits,s,1.);
    extra=surface_research::narrow_slave_assist_gate(extra[1],base.coupling_torque[1]);
    desired[1].t+=extra[1];
    const auto gains=native_gains(s);near(gains.kp,0.);near(gains.kd,b+2*d);near(extra[0],0.);
    const double fa=-b*va-d*(va-direction*vb),fb=-b*vb-d*(vb-direction*va)+extra[1];
    std::array<AxisLimits,2> limits{};
    for(int native_direction:{-1,1})for(double recovery:{0.,.25,1.})for(double budget:{0.,.3}){
      limits[1].direction=native_direction;s.max_torque=budget;
      const auto out=symmetric_targets(desired,samples,limits,s,recovery);
      for(size_t i=0;i<2;++i){near(out.targets[i].kd,gains.kd*out.gain_scale);assert(std::isfinite(out.estimated_torque[i]));if(budget>0)assert(std::abs(out.estimated_torque[i])<=budget+1e-9);}
      near(out.friction_torque[0],0.);near(out.friction_torque[1],extra[1]*recovery);
      const double spring=.64*std::tanh(-k*.01/.64);
      near(out.raw_torque[0],spring+fa);near(out.raw_torque[1],-direction*spring+fb);++encoded;
    }
    ++cases;
  }
  std::cout<<cases<<" core cases, "<<encoded<<" encoded recovery/budget cases passed\n";
}
