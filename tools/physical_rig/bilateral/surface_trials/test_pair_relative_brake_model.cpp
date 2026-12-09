#include <dm_motor_bilateral_control/bilateral.hpp>
#include <dm_motor_bilateral_control/pair_relative_brake.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;
unsigned negatives=0;
void near(double a,double b) {assert(std::abs(a-b)<1e-10);}
template<class F> void rejects(F f) {
  bool bad=false;try {f();}catch(const std::invalid_argument&) {bad=true;}
  assert(bad);++negatives;
}
Settings selected() {
  Settings s;s.control_mode=ControlMode::DifferentialTorque;
  s.stiffness=200;s.local_damping=.5;s.coupling_damping=.25;
  s.research_margin_064=true;s.research_pair_relative_brake=true;return s;
}
int main() {
  constexpr double bin=100./4095;unsigned laws=0,encoded=0;
  for(int direction:{-1,1})for(double va:{-.4,-.15,-bin,0.,bin,.15,.4})
  for(double vb:{-.4,-.15,-bin,0.,bin,.15,.4}) {
    auto b=pair_relative_brake(va,vb,direction,bin);
    near(b[0]+direction*b[1],0.);
    assert(b[0]*va+b[1]*vb<=1e-14 && std::abs(b[0])<=.2 && std::abs(b[1])<=.2);
    auto reverse=pair_relative_brake(-va,-vb,direction,bin);
    near(b[0],-reverse[0]);near(b[1],-reverse[1]);
    if(std::abs(vb-direction*va)<=bin) {near(b[0],0.);near(b[1],0.);}
    for(double k:{20.,50.,100.,200.,300.,500.,750.,1000.})
    for(auto bd:{std::array<double,2>{{.25,0.}},std::array<double,2>{{.5,.25}},std::array<double,2>{{1.5,.35}}})
    for(int da:{-1,1})for(int db:{-1,1})for(double recovery:{0.,.25,1.})for(double budget:{0.,.3}) {
      auto s=selected();s.stiffness=k;s.direction=direction;s.local_damping=bd[0];s.coupling_damping=bd[1];s.max_torque=budget;s.validate();
      std::array<AxisLimits,2> limits{};limits[0].direction=da;limits[1].direction=db;
      limits[0].mapping.v=limits[1].mapping.v=50.;
      std::array<Sample,2> latest{{{1.,.001,va-da*bin/2,0.,1},{1.,0.,vb-db*bin/2,0.,1}}};
      auto reference=latest;reference[0].velocity=va;reference[1].velocity=vb;
      const auto desired=shared_reference_targets(reference,{0.,0.},s);
      auto out=symmetric_targets(desired,latest,limits,s,recovery);
      s.research_pair_relative_brake=false;auto base=symmetric_targets(desired,latest,limits,s,recovery);
      double nominal_power=0;
      for(size_t a=0;a<2;++a) {
        near(out.pair_relative_brake_torque[a],recovery*b[a]);
        near(out.raw_torque[a]-base.raw_torque[a],b[a]);
        nominal_power+=(out.raw_torque[a]-base.raw_torque[a])*(a==0?va:vb);
        if(budget==0) {near(out.targets[a].t-base.targets[a].t,recovery*b[a]);near(out.targets[a].v,base.targets[a].v);}
        const auto&t=out.targets[a];const auto&l=limits[a];
        near(t.kd,(bd[0]+2*bd[1])*out.gain_scale);assert(t.kp==0);
        dm_motor::Command native{l.direction*(t.p-l.offset),l.direction*t.v,t.kp,t.kd,l.direction*t.t};
        auto d=dm_motor::decode_mit(dm_motor::mit_frame(1,native,l.mapping),l.mapping);
        near(out.estimated_torque[a],l.direction*(d.kd*(d.v-l.direction*latest[a].velocity)+d.t));
        if(budget>0)assert(std::abs(out.estimated_torque[a])<=budget+1e-9);
      }
      assert(nominal_power<=1e-10);++encoded;
    }
    ++laws;
  }
  auto b=pair_relative_brake(0,.4,1,bin);near(b[0],.2);near(b[1],-.2);
  for(double x:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    rejects([&]{pair_relative_brake(x,0,1,bin);});rejects([&]{pair_relative_brake(0,x,1,bin);});
    rejects([&]{pair_relative_brake(0,0,1,x);});
  }
  rejects([&]{pair_relative_brake(0,0,0,bin);});rejects([&]{pair_relative_brake(0,0,1,-1);});
  for(double k:{19.99,1000.01}) {auto s=selected();s.stiffness=k;rejects([&]{s.validate();});}
  for(double k:{20.,20.25,999.5,1000.}) {auto s=selected();s.stiffness=k;s.validate();}
  for(double v:{.249,1.501}) {auto s=selected();s.local_damping=v;rejects([&]{s.validate();});}
  for(double v:{-.001,.351}) {auto s=selected();s.coupling_damping=v;rejects([&]{s.validate();});}
  for(auto mode:{ControlMode::Native,ControlMode::SharedReference}) {auto s=selected();s.control_mode=mode;rejects([&]{s.validate();});}
  {auto s=selected();s.coupling_mode=CouplingMode::ALeadsB;rejects([&]{s.validate();});}
  {auto s=selected();s.research_slave_overrun_brake=true;rejects([&]{s.validate();});}
  {auto s=selected();s.nearest_feedforward=true;rejects([&]{s.validate();});}
  {auto s=selected();s.friction_compensation_enabled=true;rejects([&]{s.validate();});}
  {auto s=selected();s.extra_viscous[0]=.1;rejects([&]{s.validate();});}
  std::cout<<laws<<" reciprocal laws, "<<encoded<<" range/codec/budget/recovery cases, "<<negatives<<" negative checks passed\n";
}
