// Test the copied candidate core, including quantization and per-axis capabilities.
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace dm_motor_bilateral_control;
void near(double a,double b) {assert(std::abs(a-b)<1e-11);}
template<class F> void rejects(F f) {
  bool bad=false;try {f();}catch(const std::invalid_argument&) {bad=true;}assert(bad);
}
int main() {
  unsigned steady=0,encoded=0;
  for(int direction:{-1,1})for(double va:{-.4,-.15,0.,.15,.4})
  for(double vb:{-.4,-.15,0.,.15,.4}) {
    Settings s;s.control_mode=ControlMode::DifferentialTorque;s.direction=direction;
    s.stiffness=200.;s.local_damping=.5;s.coupling_damping=.25;
    s.research_margin_064=true;s.research_slave_native_damping=true;
    std::array<Sample,2> samples{{{1.,.001,va,0.,1},{1.,0.,vb,0.,1}}};
    auto desired=shared_reference_targets(samples,{0.,0.},s);
    near(desired[0].kd,1.);near(desired[1].kd,1.5);
    const double fa=desired[0].kd*(desired[0].v-va);
    const double fb=desired[1].kd*(desired[1].v-vb);
    near(fa,-.5*va-.25*(va-direction*vb));
    near(fb,-1.*vb-.25*(vb-direction*va));
    near(fa*va+fb*vb,-.5*va*va-vb*vb-.25*std::pow(va-direction*vb,2));
    s.research_slave_native_damping=false;auto base=shared_reference_targets(samples,{0.,0.},s);
    near(base[0].v,desired[0].v);near(base[1].kd*base[1].v,desired[1].kd*desired[1].v);
    s.research_slave_native_damping=true;
    for(int native_direction:{-1,1})for(double recovery:{0.,.25,1.})for(double budget:{0.,.3}) {
      std::array<AxisLimits,2> limits{};limits[1].direction=native_direction;s.max_torque=budget;
      auto out=symmetric_targets(desired,samples,limits,s,recovery);
      near(out.targets[0].kd,out.gain_scale);near(out.targets[1].kd,1.5*out.gain_scale);
      double spring=.64*std::tanh(-200*.001/.64);
      near(out.raw_torque[0],spring+fa);near(out.raw_torque[1],-direction*spring+fb);
      for(size_t a=0;a<2;++a) {
        const auto &t=out.targets[a];const auto &l=limits[a];
        dm_motor::Command native{l.direction*(t.p-l.offset),l.direction*t.v,t.kp,t.kd,l.direction*t.t};
        auto d=dm_motor::decode_mit(dm_motor::mit_frame(1,native,l.mapping),l.mapping);
        near(out.estimated_torque[a],l.direction*(d.kd*(d.v-l.direction*samples[a].velocity)+d.t));
        if(budget>0)assert(std::abs(out.estimated_torque[a])<=budget+1e-9);
      }
      ++encoded;
    }
    ++steady;
  }
  Settings s;s.control_mode=ControlMode::DifferentialTorque;s.stiffness=200;
  s.local_damping=.5;s.coupling_damping=.25;s.research_margin_064=true;
  s.research_slave_native_damping=true;
  rejects([&]{native_gains_for_axis(s,2);});
  for(auto mode:{ControlMode::Native,ControlMode::SharedReference}) {
    s.control_mode=mode;rejects([&]{s.validate();});
  }
  s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::ALeadsB;
  rejects([&]{s.validate();});s.coupling_mode=CouplingMode::Bilateral;
  s.stiffness=500;rejects([&]{s.validate();});s.stiffness=200;
  s.friction_compensation_enabled=true;rejects([&]{s.validate();});s.friction_compensation_enabled=false;
  std::array<Sample,2> samples{};std::array<AxisLimits,2> limits{};
  limits[1].command.kd=1.2;auto desired=shared_reference_targets(samples,{0.,0.},s);
  rejects([&]{symmetric_targets(desired,samples,limits,s,1.);});
  std::cout<<steady<<" steady identities, "<<encoded<<" encoded budget/recovery cases, 7 negative checks passed\n";
}
