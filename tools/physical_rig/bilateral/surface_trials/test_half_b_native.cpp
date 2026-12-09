// Actual copied core and production codec; finite checks, not a stability proof.
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace dm_motor_bilateral_control;
void near(double a,double b){assert(std::abs(a-b)<2e-12);}
template<class F> void rejects(F f){bool bad=false;try{f();}catch(const std::invalid_argument&){bad=true;}assert(bad);}
Settings selected(){Settings s;s.control_mode=ControlMode::DifferentialTorque;
  s.research_half_b_native=true;s.research_margin_064=true;
  s.stiffness=500.;s.local_damping=.5;s.coupling_damping=.25;return s;}
int main(){
  unsigned dc=0,encoded=0;
  for(int direction:{-1,1})for(double va:{-.2,-.02,0.,.02,.2})
  for(double vb:{-.15,-.02,0.,.02,.15})for(double error:{-.02,0.,.02}){
    auto s=selected();s.direction=direction;s.validate();
    std::array<Sample,2> samples{{{1.,error,va,0.,1},{1.,0.,vb,0.,1}}};
    auto desired=shared_reference_targets(samples,{0.,0.},s);
    near(desired[0].kd,1.);near(desired[1].kd,.5);
    const double fa=desired[0].kd*(desired[0].v-va);
    const double fb=desired[1].kd*(desired[1].v-vb);
    near(fa,-.5*va-.25*(va-direction*vb));
    near(fb,-.25*(vb-direction*va));
    near(fa*va+fb*vb,-.5*va*va-.25*std::pow(va-direction*vb,2));++dc;
    auto baseline=s;baseline.research_half_b_native=false;
    const auto old=shared_reference_targets(samples,{0.,0.},baseline);
    near(desired[0].v,old[0].v);near(desired[1].v,2.*old[1].v);
    near(desired[0].p,old[0].p);near(desired[1].p,old[1].p);
    for(int native_direction:{-1,1})for(double recovery:{0.,.25,1.})for(double budget:{0.,.3}){
      std::array<AxisLimits,2> limits{};limits[1].direction=native_direction;s.max_torque=budget;
      const auto out=symmetric_targets(desired,samples,limits,s,recovery);
      near(out.targets[0].kd,out.gain_scale);near(out.targets[1].kd,.5*out.gain_scale);
      const double spring=.64*std::tanh(-500.*error/.64);
      near(out.raw_torque[0],spring+fa);near(out.raw_torque[1],-direction*spring+fb);
      near(out.coupling_torque[1],-direction*out.coupling_torque[0]);
      for(size_t i=0;i<2;++i){
        auto native=out.targets[i];native.p=limits[i].direction*(native.p-limits[i].offset);
        native.v*=limits[i].direction;native.t*=limits[i].direction;
        const auto v=dm_motor::decode_mit(dm_motor::mit_frame(1,native,limits[i].mapping),limits[i].mapping);
        near(out.estimated_torque[i],limits[i].direction*(v.kd*(v.v-limits[i].direction*samples[i].velocity)+v.t));
        near(v.kp,0.);assert(v.kd<=out.targets[i].kd+1e-12);
        assert(out.targets[i].kd-v.kd<5./4095.+1e-12);
        if(budget>0)assert(std::abs(out.estimated_torque[i])<=budget+1e-9);
      }
      ++encoded;
    }
  }
  auto s=selected();rejects([&]{native_gains_for_axis(s,2);});
  for(int kind=0;kind<9;++kind){auto x=s;
    if(kind==0)x.control_mode=ControlMode::Native;
    if(kind==1)x.control_mode=ControlMode::SharedReference;
    if(kind==2)x.coupling_mode=CouplingMode::ALeadsB;
    if(kind==3)x.stiffness=1000.;if(kind==4)x.local_damping=.4;
    if(kind==5)x.coupling_damping=.3;if(kind==6)x.nearest_feedforward=true;
    if(kind==7)x.friction_compensation_enabled=true;if(kind==8)x.extra_viscous[1]=.1;
    rejects([&]{x.validate();});
  }
  std::array<Sample,2> samples{};std::array<AxisLimits,2> limits{};
  auto desired=shared_reference_targets(samples,{0.,0.},s);
  limits[0].command.kd=.8;rejects([&]{symmetric_targets(desired,samples,limits,s,1.);});
  limits[0].command.kd=5.;limits[1].command.kd=.4;
  rejects([&]{symmetric_targets(desired,samples,limits,s,1.);});
  std::cout<<dc<<" DC matrix/nominal power cases, "<<encoded<<" codec/budget cases, 12 rejections passed\n";
}
