#include <known_free_follower.hpp>
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

using namespace dm_motor_bilateral_control;
using surface_research::KnownFreeFollower;
void near(double a,double b,double tolerance=1e-12) {assert(std::abs(a-b)<tolerance);}
template<class F> void rejects(F f) {
  bool yes=false;try {f();} catch (const std::invalid_argument&) {yes=true;}assert(yes);
}
int main() {
  KnownFreeFollower helper(-1,1,true);
  near(helper.contact_weight(0),0);near(helper.contact_weight(-.99),1);
  near(helper.contact_weight(.99),1);near(helper.contact_weight(1.1),1);
  near(helper.contact_weight(.965),.5);
  double previous=0;
  for(int i=0;i<=100;++i) {
    const double position=.95+.03*i/100.;
    const double weight=helper.contact_weight(position);
    assert(weight>=previous-1e-14 && weight>=0 && weight<=1);previous=weight;
    near(weight,helper.contact_weight(-position));
  }
  rejects([]{KnownFreeFollower bad(1,1,true);});
  rejects([]{KnownFreeFollower bad(1,0,true);});
  rejects([]{KnownFreeFollower bad(std::numeric_limits<double>::quiet_NaN(),1,true);});

  // Analytic constant-error PI, exact cap, same-time no integration, reversal,
  // contact decay, and STOP reset. These are not physical stability claims.
  const std::array<double,2> origins{{0,0}}, velocity{{0,0}}, base{{-.04,.04}};
  for(int i=0;i<=600;++i) {
    auto step=helper.update(i*.002,{.002,0},origins,velocity,base,.8,.25,1);
    near(step.integral,std::min(.2,i*.0004));
    near(step.extra_ff[0],.04);
    const auto duplicate=helper.update(i*.002,{.002,0},origins,velocity,base,.8,.25,1);
    near(duplicate.integral,step.integral);
  }
  const auto saved=helper;
  rejects([&]{helper.update(1.19,{.002,0},origins,velocity,base,.8,.25,1);});
  rejects([&]{helper.update(1.221,{.002,0},origins,velocity,base,.8,.25,1);});
  rejects([&]{helper.update(1.2,{.003,0},origins,velocity,base,.8,.25,1);});
  rejects([&]{helper.update(1.202,{.002,0},origins,velocity,base,0,.25,1);});
  rejects([&]{helper.update(1.202,{.002,0},origins,velocity,base,.8,.25,0);});
  rejects([&]{helper.update(1.202,{.002,0},origins,{NAN,0},base,.8,.25,1);});
  auto independent=saved;
  near(helper.update(1.202,{-.002,0},origins,velocity,base,.8,.25,1).integral,
       independent.update(1.202,{-.002,0},origins,velocity,base,.8,.25,1).integral);
  const double before=helper.integral();
  auto contact=helper.update(1.204,{.002,-.99},{0,-.99},velocity,base,.8,.25,1);
  near(contact.integral,before*std::exp(-.002/.1));
  assert((contact.extra_ff==std::array<double,2>{} && contact.extra_velocity_a==0.));
  helper.reset();near(helper.update(20,{.002,0},origins,velocity,base,.8,.25,1).integral,0);

  // Equal/opposite trajectories must give equal/opposite corrections/state.
  KnownFreeFollower positive(-1,1,true),negative(-1,1,true);
  for(int i=0;i<=1000;++i) {
    const double t=i*.002,e=.003*std::sin(7*t),va=.1*std::sin(11*t),vb=.08*std::cos(5*t);
    const double spring=.64*std::tanh(20*e/.64);
    auto a=positive.update(t,{e,0},origins,{va,vb},{-spring,spring},.8,.25,1);
    auto b=negative.update(t,{-e,0},origins,{-va,-vb},{spring,-spring},.8,.25,1);
    near(a.integral,-b.integral);near(a.extra_ff[0],-b.extra_ff[0]);
    near(a.extra_ff[1],-b.extra_ff[1]);near(a.extra_velocity_a,-b.extra_velocity_a);
  }

  // Full contact leaves the complete encoded target unchanged for the entire
  // nominal K and damping range, including recovery scaling and both signs.
  unsigned contact_cases=0,free_cases=0;
  for(double stiffness:{20.,35.,100.,200.,500.,1000.})
  for(double local:{.25,.5,1.5}) for(double coupling:{0.,.25,.35})
  for(int direction:{-1,1}) for(double recovery:{0.,.25,1.}) {
    Settings s;s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::Bilateral;
    s.research_margin_064=true;s.stiffness=stiffness;s.local_damping=local;
    s.coupling_damping=coupling;s.direction=direction;s.validate();
    std::array<Sample,2> samples{{{1.,.001,.02,0.,1},{1.,.99,-.01,0.,1}}};
    const std::array<double,2> origin{{0,.99}},v{{.02,-.01}},q{{.001,.99}};
    auto desired=shared_reference_targets(samples,origin,s);
    std::array<AxisLimits,2> limits{};
    const auto base_output=symmetric_targets(desired,samples,limits,s,recovery);
    KnownFreeFollower f(-1,1,true);
    auto extra=f.update(1,q,origin,v,base_output.coupling_torque,native_gains(s).kd,coupling,direction);
    assert((extra.contact_weight==1. && extra.extra_ff==std::array<double,2>{}));
    for(size_t a=0;a<2;++a) desired[a].t+=extra.extra_ff[a];
    desired[0].v+=extra.extra_velocity_a;
    const auto changed=symmetric_targets(desired,samples,limits,s,recovery);
    for(size_t a=0;a<2;++a) {
      const auto lhs=dm_motor::mit_frame(a+1,base_output.targets[a],limits[a].mapping);
      const auto rhs=dm_motor::mit_frame(a+1,changed.targets[a],limits[a].mapping);
      assert(lhs.data==rhs.data);
    }
    ++contact_cases;
  }
  for(double va:{-.1,0.,.1}) for(double vb:{-.1,0.,.1}) for(int direction:{-1,1}) {
    Settings s;s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::Bilateral;
    s.research_margin_064=true;s.stiffness=20.;s.local_damping=.5;s.coupling_damping=.25;
    s.research_native_lowpass=true;s.direction=direction;s.validate();
    std::array<Sample,2> samples{{{1.,.003,va,0.,1},{1.,0.,vb,0.,1}}};
    auto desired=shared_reference_targets(samples,{0,0},s);
    desired[0].t=-.2*va;desired[1].t=-.2*vb;
    std::array<AxisLimits,2> limits{};
    auto baseline=symmetric_targets(desired,samples,limits,s,1);
    KnownFreeFollower f(-1,1,false);
    const auto extra=f.update(1,{.003,0},{0,0},{va,vb},baseline.coupling_torque,.8,.25,direction);
    for(size_t a=0;a<2;++a) desired[a].t+=extra.extra_ff[a];
    desired[0].v+=extra.extra_velocity_a;
    auto output=symmetric_targets(desired,samples,limits,s,1);
    near(output.raw_torque[0],-.5*va);
    const double spring=direction*.64*std::tanh(20*.003/.64);
    near(output.raw_torque[1],spring-.5*vb-.25*(vb-direction*va));
    for(size_t a=0;a<2;++a) {
      auto d=dm_motor::decode_mit(dm_motor::mit_frame(a+1,output.targets[a],limits[a].mapping),limits[a].mapping);
      near(output.estimated_torque[a],d.kd*(d.v-samples[a].velocity)+d.t);
      assert(d.kp==0. && std::abs(output.estimated_torque[a])<.8);
    }
    ++free_cases;
  }
  std::cout<<"Contact full-target parity "<<contact_cases<<", free nominal/codec "<<free_cases
    <<"; analytic PI/cap/decay, mirror, geometry, reset/rejection checks passed\n";
}
