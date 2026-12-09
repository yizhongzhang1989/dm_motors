// Actual private core: instantaneous law, positions and encoded torque budgets.
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace dm_motor_bilateral_control;
void near(double a,double b){assert(std::abs(a-b)<1e-12);}
unsigned negatives=0;
template<class F> void rejects(F f){bool bad=false;try{f();}catch(const std::invalid_argument&){bad=true;}assert(bad);++negatives;}
int main(){
  unsigned cases=0,encoded=0;
  for(double k:{20.,500.,1000.})for(double b:{.25,.4,.65,1.5})for(double d:{0.,.3,.35})
  for(int direction:{-1,1})for(double va:{-.2,0.,.2})for(double vb:{-.15,0.,.15}){
    Settings s;s.control_mode=ControlMode::DifferentialTorque;s.direction=direction;
    s.research_cross_velocity_only=true;s.stiffness=k;s.local_damping=b;s.coupling_damping=d;
    std::array<Sample,2> samples{{{1.,.01,va,0.,1},{1.,0.,vb,0.,1}}};
    const auto baseline=shared_reference_targets(samples,{0.,0.},s);
    s.research_cross_filtered_local=true;
    const auto desired=shared_reference_targets(samples,{0.,0.},s);
    const auto gains=native_gains(s);near(gains.kp,0.);near(gains.kd,b+d);
    for(size_t i=0;i<2;++i){near(desired[i].p,baseline[i].p);near(desired[i].kd,baseline[i].kd);near(desired[i].t,baseline[i].t);}
    const double fa=gains.kd*(desired[0].v-va),fb=gains.kd*(desired[1].v-vb);
    near(fa,-(b+.25)*va-d*(va-direction*vb));near(fb,-(b+.25)*vb-d*(vb-direction*va));
    near(fa*va+fb*vb,-(b+.25)*(va*va+vb*vb)-d*std::pow(va-direction*vb,2));
    std::array<AxisLimits,2> limits{};
    for(int native_direction:{-1,1})for(double recovery:{0.,.25,1.})for(double budget:{0.,.3}){
      limits[1].direction=native_direction;s.max_torque=budget;
      const auto out=symmetric_targets(desired,samples,limits,s,recovery);
      for(size_t i=0;i<2;++i){near(out.targets[i].kd,gains.kd*out.gain_scale);assert(std::isfinite(out.estimated_torque[i]));if(budget>0)assert(std::abs(out.estimated_torque[i])<=budget+1e-9);}
      const double spring=.64*std::tanh(-k*.01/.64);
      near(out.raw_torque[0],spring+fa);near(out.raw_torque[1],-direction*spring+fb);++encoded;
    }
    ++cases;
  }
  Settings s;s.control_mode=ControlMode::DifferentialTorque;
  s.research_cross_velocity_only=true;s.research_cross_filtered_local=true;
  s.local_damping=.4;s.coupling_damping=.3;
  s.research_cross_velocity_only=false;rejects([&]{s.validate();});s.research_cross_velocity_only=true;
  for(auto mode:{ControlMode::Native,ControlMode::SharedReference}){s.control_mode=mode;rejects([&]{s.validate();});}
  s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::ALeadsB;rejects([&]{s.validate();});
  s.coupling_mode=CouplingMode::Bilateral;s.local_damping=0;s.coupling_damping=0;rejects([&]{s.validate();});
  s.local_damping=5.;s.coupling_damping=.3;rejects([&]{s.validate();});
  s.local_damping=.4;std::array<Sample,2> samples{};std::array<AxisLimits,2> limits{};limits[1].command.kd=.6;
  const auto desired=shared_reference_targets(samples,{0.,0.},s);rejects([&]{symmetric_targets(desired,samples,limits,s,1.);});
  std::cout<<cases<<" simultaneous damping/position cases, "<<encoded<<" encoded recovery/budget cases and "<<negatives<<" negative checks passed\n";
}
