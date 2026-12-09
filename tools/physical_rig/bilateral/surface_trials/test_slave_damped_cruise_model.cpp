// Exercise the actual copied controller, including native codec and budget paths.
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <slave_peer_cruise_assist.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace dm_motor_bilateral_control;
void near(double a,double b){assert(std::abs(a-b)<1e-12);}
template<class F> void rejects(F f){bool bad=false;try{f();}catch(const std::invalid_argument&){bad=true;}assert(bad);}
int main(){
  unsigned cases=0, encoded=0;
  for(double k:{20.,500.,1000.})for(double b:{0.,.4,.65,1.5})for(double d:{0.,.3,.35})
  for(int direction:{-1,1})for(double va:{-.2,0.,.2})for(double vb:{-.15,0.,.15}){
    Settings s;s.control_mode=ControlMode::DifferentialTorque;s.direction=direction;
    s.research_cross_velocity_only=true;s.research_cross_slave_damped=true;
    s.stiffness=k;s.local_damping=b;s.coupling_damping=d;
    std::array<Sample,2> samples{{{1.,.01,va,0.,1},{1.,0.,vb,0.,1}}};
    auto desired=shared_reference_targets(samples,{0.,0.},s);
    const auto extra=surface_research::slave_peer_cruise_assist(va,direction);desired[1].t+=extra[1];
    const double ga=native_gains_for_axis(s,0).kd,gb=native_gains_for_axis(s,1).kd;
    near(ga,b+d);near(gb,b+d+.30);near(desired[0].kd,ga);near(desired[1].kd,gb);
    const double fa=ga*(desired[0].v-va),fb=gb*(desired[1].v-vb)+extra[1];
    near(fa,-b*va-d*(va-direction*vb));near(fb,-(b+.30)*vb-d*(vb-direction*va)+extra[1]);
    near(fa*va+fb*vb-extra[1]*vb,-b*va*va-(b+.30)*vb*vb-d*std::pow(va-direction*vb,2));
    std::array<AxisLimits,2> limits{};
    for(int native_direction:{-1,1})for(double recovery:{0.,.25,1.})for(double budget:{0.,.3}){
      limits[1].direction=native_direction;s.max_torque=budget;
      const auto out=symmetric_targets(desired,samples,limits,s,recovery);
      near(out.targets[0].kd,ga*out.gain_scale);near(out.targets[1].kd,gb*out.gain_scale);
      const double spring=.64*std::tanh(-k*.01/.64);
      near(out.raw_torque[0],spring+fa);near(out.raw_torque[1],-direction*spring+fb);
      for(size_t i=0;i<2;++i){
        assert(std::isfinite(out.estimated_torque[i]));
        assert(out.decoded_kd_by_axis[i]<=out.targets[i].kd+1e-12);
        assert(out.targets[i].kd-out.decoded_kd_by_axis[i]<5./4095.+1e-12);
        near(out.decoded_kp_by_axis[i],0.);
        if(budget>0)assert(std::abs(out.estimated_torque[i])<=budget+1e-9);
      }
      ++encoded;
    }
    ++cases;
  }
  Settings s;s.control_mode=ControlMode::DifferentialTorque;
  s.research_cross_velocity_only=true;s.research_cross_slave_damped=true;
  s.local_damping=.4;s.coupling_damping=.3;
  rejects([&]{native_gains_for_axis(s,2);});
  s.research_cross_velocity_only=false;rejects([&]{s.validate();});s.research_cross_velocity_only=true;
  for(auto mode:{ControlMode::Native,ControlMode::SharedReference}){s.control_mode=mode;rejects([&]{s.validate();});}
  s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::ALeadsB;rejects([&]{s.validate();});
  s.coupling_mode=CouplingMode::Bilateral;s.local_damping=4.5;rejects([&]{s.validate();});
  s.local_damping=.4;std::array<Sample,2> samples{};std::array<AxisLimits,2> limits{};
  limits[1].command.kd=.8;
  auto desired=shared_reference_targets(samples,{0.,0.},s);
  rejects([&]{symmetric_targets(desired,samples,limits,s,1.);});
  std::cout<<cases<<" damping plus active assistance cases, "<<encoded<<" encoded recovery/budget cases and seven negative checks passed\n";
}
