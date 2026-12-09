#include <dm_motor_bilateral_control/bilateral.hpp>
#include <dm_motor_bilateral_control/slave_overrun_brake.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <limits>
#include <stdexcept>
using namespace dm_motor_bilateral_control;
void near_at(double a,double b,int line) {
  if(!(std::abs(a-b)<1e-11)) {
    std::cerr<<std::setprecision(17)<<"Line "<<line<<": "<<a<<" != "<<b<<'\n';
    assert(false);
  }
}
#define near(a,b) near_at(a,b,__LINE__)
template<class F> void rejects(F f) {
  bool bad=false;try {f();}catch(const std::invalid_argument&) {bad=true;}assert(bad);
}
int main() {
  constexpr double bin=100./4095;
  unsigned laws=0,encoded=0;
  for(int direction:{-1,1})for(double va:{-.4,-.15,-bin,0.,bin,.15,.4})
  for(double vb:{-.4,-.15,-bin,0.,bin,.15,.4}) {
    const double brake=slave_overrun_brake(va,vb,direction,bin);
    assert(brake*vb<=1e-14 && std::abs(brake)<=.1);
    near(brake,-slave_overrun_brake(-va,-vb,direction,bin));
    if(vb==direction*va || std::abs(vb)<=bin ||
      (va*vb*direction>=0 && std::abs(vb)<=std::abs(va)+bin)) {near(brake,0.);}
    for(int da:{-1,1})for(int db:{-1,1})for(double recovery:{0.,.25,1.})for(double budget:{0.,.3})for(double scale:{1.,2.}) {
      Settings s;s.control_mode=ControlMode::DifferentialTorque;s.direction=direction;
      s.stiffness=200;s.local_damping=.5;s.coupling_damping=.25;
      s.research_margin_064=true;s.research_slave_overrun_brake=true;s.max_torque=budget;s.research_slave_overrun_scale=scale;
      std::array<AxisLimits,2> limits{};limits[0].direction=da;limits[1].direction=db;
      // This rig uses +/-50 rad/s; the library default mapping is +/-30.
      limits[0].mapping.v=limits[1].mapping.v=50.;
      std::array<Sample,2> samples{{{1.,.001,va-da*bin/2,0.,1},{1.,0.,vb-db*bin/2,0.,1}}};
      auto reference=samples;reference[0].velocity=va;reference[1].velocity=vb;
      const auto desired=shared_reference_targets(reference,{0.,0.},s);
      auto out=symmetric_targets(desired,samples,limits,s,recovery);
      near(out.slave_overrun_brake_torque,recovery*scale*brake);
      s.research_slave_overrun_brake=false;s.research_slave_overrun_scale=1.;auto base=symmetric_targets(desired,samples,limits,s,recovery);
      near(out.raw_torque[0],base.raw_torque[0]);near(out.raw_torque[1]-base.raw_torque[1],scale*brake);
      if(budget==0) {
        near(out.targets[0].t,base.targets[0].t);near(out.targets[0].v,base.targets[0].v);
        near(out.targets[1].t-base.targets[1].t,recovery*scale*brake);
        assert((out.estimated_torque[1]-base.estimated_torque[1])*vb<=1e-11);
      }
      for(size_t a=0;a<2;++a) {
        const auto&t=out.targets[a];const auto&l=limits[a];
        near(t.kd,out.gain_scale);assert(t.kp==0);
        dm_motor::Command native{l.direction*(t.p-l.offset),l.direction*t.v,t.kp,t.kd,l.direction*t.t};
        auto d=dm_motor::decode_mit(dm_motor::mit_frame(1,native,l.mapping),l.mapping);
        near(out.estimated_torque[a],l.direction*(d.kd*(d.v-l.direction*samples[a].velocity)+d.t));
        if(budget>0)assert(std::abs(out.estimated_torque[a])<=budget+1e-9);
      }
      ++encoded;
    }
    ++laws;
  }
  near(slave_overrun_brake(0,.3,1,bin),-.1);
  near(slave_overrun_brake(0,-.3,1,bin),.1);
  rejects([&]{slave_overrun_brake(0,0,0,bin);});
  rejects([&]{slave_overrun_brake(0,0,1,-1);});
  rejects([&]{slave_overrun_brake(std::numeric_limits<double>::quiet_NaN(),0,1,bin);});
  Settings s;s.control_mode=ControlMode::DifferentialTorque;s.stiffness=200;
  s.local_damping=.5;s.coupling_damping=.25;s.research_margin_064=true;s.research_slave_overrun_brake=true;
  for(auto mode:{ControlMode::Native,ControlMode::SharedReference}) {
    s.control_mode=mode;rejects([&]{s.validate();});
  }
  s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::ALeadsB;
  rejects([&]{s.validate();});s.coupling_mode=CouplingMode::Bilateral;
  s.stiffness=500;rejects([&]{s.validate();});s.stiffness=200;
  s.friction_compensation_enabled=true;rejects([&]{s.validate();});
  s.friction_compensation_enabled=false;
  for(double scale:{-1.,0.,1.5,3.,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    s.research_slave_overrun_scale=scale;rejects([&]{s.validate();});
  }
  s.research_slave_overrun_scale=2.;s.validate();
  s.research_slave_overrun_brake=false;rejects([&]{s.validate();});
  std::cout<<laws<<" brake laws, "<<encoded<<" full encoded budget/recovery cases, 15 negative checks passed\n";
}
