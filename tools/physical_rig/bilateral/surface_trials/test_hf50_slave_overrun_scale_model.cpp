// HF50 ceiling candidate: original core/codec tests and static DC-gain checks.
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <dm_motor_bilateral_control/slave_overrun_brake.hpp>
#include <cassert>
#include <dm_motor_bilateral_control/spring_response.hpp>
#include "zero_start_spring.hpp"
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
unsigned negatives=0;
template<class F> void rejects(F f) {
  ++negatives;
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
    for(double k:{20.,20.25,35.,50.,75.,100.,200.,300.,500.,750.,999.5,1000.})
    for(auto bd:{std::array<double,2>{{.25,0.}},std::array<double,2>{{.5,.25}},std::array<double,2>{{1.5,.35}}})
    for(int da:{-1,1})for(int db:{-1,1})for(double recovery:{0.,.25,1.})for(double budget:{0.,.3})for(double scale:{1.,2.}) {
      Settings s;s.friction_compensation_fraction=0.;s.control_mode=ControlMode::DifferentialTorque;s.direction=direction;
      s.stiffness=k;s.local_damping=bd[0];s.coupling_damping=bd[1];s.research_overrun_range=true;
      s.research_margin_064=true;s.research_slave_overrun_brake=true;s.research_slave_overrun_scale=scale;s.max_torque=budget;s.validate();
      std::array<AxisLimits,2> limits{};limits[0].direction=da;limits[1].direction=db;
      // This rig uses +/-50 rad/s; the library default mapping is +/-30.
      limits[0].mapping.v=limits[1].mapping.v=50.;
      std::array<Sample,2> samples{{{1.,.001,va-da*bin/2,0.,1},{1.,0.,vb-db*bin/2,0.,1}}};
      auto reference=samples;reference[0].velocity=va;reference[1].velocity=vb;
      const auto desired=shared_reference_targets(reference,{0.,0.},s);
      auto out=symmetric_targets(desired,samples,limits,s,recovery);
      near(out.slave_overrun_brake_torque,recovery*scale*brake);
      s.research_slave_overrun_brake=false;s.research_slave_overrun_scale=1.;s.research_overrun_range=false;auto base=symmetric_targets(desired,samples,limits,s,recovery);
      near(out.raw_torque[0],base.raw_torque[0]);near(out.raw_torque[1]-base.raw_torque[1],scale*brake);
      if(budget==0) {
        near(out.targets[0].t,base.targets[0].t);near(out.targets[0].v,base.targets[0].v);
        near(out.targets[1].t-base.targets[1].t,recovery*scale*brake);
        assert((out.estimated_torque[1]-base.estimated_torque[1])*vb<=1e-11);
      }
      for(size_t a=0;a<2;++a) {
        const auto&t=out.targets[a];const auto&l=limits[a];
        near(t.kd,(bd[0]+2*bd[1])*out.gain_scale);assert(t.kp==0);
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
  Settings s;s.friction_compensation_fraction=0.;s.control_mode=ControlMode::DifferentialTorque;s.stiffness=200;
  s.local_damping=.5;s.coupling_damping=.25;s.research_margin_064=true;s.research_slave_overrun_brake=true;
  for(auto mode:{ControlMode::Native,ControlMode::SharedReference}) {
    s.control_mode=mode;rejects([&]{s.validate();});
  }
  s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::ALeadsB;
  rejects([&]{s.validate();});s.coupling_mode=CouplingMode::Bilateral;
  s.stiffness=500;rejects([&]{s.validate();});s.stiffness=200;
  s.friction_compensation_enabled=true;rejects([&]{s.validate();});
  s.friction_compensation_enabled=false;s.research_overrun_range=true;
  for(double bad:{19.99,1000.01,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    s.stiffness=bad;rejects([&]{s.validate();});rejects([&]{SpringResponse::selected_overrun_range(bad);});
  }
  s.stiffness=200.;
  for(double bad:{.249,1.501,std::numeric_limits<double>::quiet_NaN()}) {s.local_damping=bad;rejects([&]{s.validate();});}s.local_damping=.5;
  for(double bad:{-.001,.351,std::numeric_limits<double>::infinity()}) {s.coupling_damping=bad;rejects([&]{s.validate();});}s.coupling_damping=.25;
  s.research_slave_overrun_brake=false;rejects([&]{s.validate();});s.research_slave_overrun_brake=true;
  s.research_margin_064=false;rejects([&]{s.validate();});s.research_margin_064=true;
  s.nearest_feedforward=true;rejects([&]{s.validate();});s.nearest_feedforward=false;
  s.extra_viscous[0]=.01;rejects([&]{s.validate();});s.extra_viscous[0]=0.;
  s.extra_viscous_velocity_limit=.1;rejects([&]{s.validate();});s.extra_viscous_velocity_limit=0.;
  s.friction_compensation_fraction=.1;rejects([&]{s.validate();});s.friction_compensation_fraction=0.;
  s.research_native_dc015=true;rejects([&]{s.validate();});s.research_native_dc015=false;
  s.research_t7_cp82d32_26=true;rejects([&]{s.validate();});s.research_t7_cp82d32_26=false;
  for(double scale:{-1.,0.,1.5,3.,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    s.research_slave_overrun_scale=scale;rejects([&]{s.validate();});
  }
  s.research_slave_overrun_scale=2.;s.validate();
  s.research_slave_overrun_brake=false;rejects([&]{s.validate();});
  s.research_slave_overrun_brake=true;s.research_slave_overrun_scale=1.;
  unsigned shape_cases=0;
  double previous_high=0.;
  for(int n=0;n<=3920;++n) {
    const double k=20.+n*.25;auto response=SpringResponse::selected_overrun_range(k);
    s.stiffness=k;s.validate();response.validate_configuration(s);
    const double high=overrun_range::high(k);near(k*response.ratio(),high);
    assert(high>=previous_high-1e-12 && high<=k && high<=50.);
    assert(response.ratio()>0. && response.ratio()<=1. && response.transition_time()>=.5 && response.transition_time()<=1.5);
    assert(!response.parallel_enabled() && !response.two_tap_position());previous_high=high;
    response.update(0.,0.,.02);
    double before=0.;
    for(int i=1;i<=1800;++i) {
      double value=response.update(.001,i*.01,.02);
      assert(value>=before-1e-14 && value<=.001+1e-14);before=value;
    }
    assert(std::abs(k*response.output()-k*.001)<k*.001*1e-5);
    response.reset();assert(!response.time() && response.output()==0.);
    std::array<Sample,2> samples{{{1.,.001,0.,0.,1},{1.,0.,0.,0.,1}}};
    auto desired=shared_reference_targets(samples,{0.,0.},s);
    CommonTimePositions positions;positions.time=1.;positions.position={.001,0.};
    auto targets=surface_research::zero_start_reference(response,desired,positions,s);
    near((positions.position[0]-targets[0].p)-(positions.position[1]-targets[1].p),0.);
    ++shape_cases;
  }
  near(overrun_range::high(20),20);near(overrun_range::high(100),35);near(overrun_range::high(200),45);
  near(overrun_range::high(500),50);near(overrun_range::high(1000),50);
  for(double k:{35.,100.,200.,500.}) {
    assert(std::abs(overrun_range::high(k-1e-7)-overrun_range::high(k+1e-7))<3e-7);
  }
  auto old=SpringResponse::selected_unloaded_k200_hf_comparison(200.,.225);
  auto range=SpringResponse::selected_overrun_range(200.);
  for(int i=0;i<10000;++i) {
    const double e=.001*std::sin(i*.1),t=i*.002;
    assert(old.update(e,t,.02)==range.update(e,t,.02));
  }
  std::cout<<shape_cases<<" continuous shapes, 10000 exact old K200 response samples; ";
  std::cout<<laws<<" brake laws, "<<encoded<<" range encoded budget/recovery cases, "<<negatives<<" negative checks passed\n";
}
