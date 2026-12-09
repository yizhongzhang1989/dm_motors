// Test the actual privately copied controller functions, not a second implementation.
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace dm_motor_bilateral_control;
void near(double a,double b){assert(std::abs(a-b)<1e-12);}
int main(){
  unsigned cases=0;
  for(double k:{20.,500.,1000.})for(double b:{.25,.4,.65,1.5})for(double d:{0.,.3,.35})
  for(int direction:{-1,1})for(double va:{-.2,0.,.2})for(double vb:{-.15,0.,.15}){
    Settings s;s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::Bilateral;
    s.stiffness=k;s.local_damping=b;s.coupling_damping=d;s.direction=direction;
    std::array<Sample,2> samples{{{1.,2.,va,0.,1},{1.,3.,vb,0.,1}}};
    const std::array<double,2> origins{{1.,2.}};
    const auto old=shared_reference_targets(samples,origins,s);
    s.research_cross_velocity_only=true;
    const auto gains=native_gains(s);const auto out=shared_reference_targets(samples,origins,s);
    near(gains.kp,0.);near(gains.kd,b+d);
    for(size_t i=0;i<2;++i){near(out[i].p,old[i].p);near(out[i].kp,old[i].kp);near(out[i].t,old[i].t);}
    const double fa=gains.kd*(out[0].v-va),fb=gains.kd*(out[1].v-vb);
    near(fa,-b*va-d*(va-direction*vb));near(fb,-b*vb-d*(vb-direction*va));
    near(fa*va+fb*vb,-b*(va*va+vb*vb)-d*std::pow(va-direction*vb,2));
    // Both paths agree only when the velocity signals describe the same instant.
    near(fa,old[0].kd*(old[0].v-va));near(fb,old[1].kd*(old[1].v-vb));++cases;
  }
  Settings s;s.control_mode=ControlMode::DifferentialTorque;s.research_cross_velocity_only=true;
  s.local_damping=0;s.coupling_damping=0;
  std::array<Sample,2> samples{{{1.,0.,.1,0.,1},{1.,0.,-.1,0.,1}}};
  const auto zero=shared_reference_targets(samples,{0.,0.},s);
  near(zero[0].v,0);near(zero[1].v,0);near(zero[0].kd,0);
  for(auto mode:{ControlMode::Native,ControlMode::SharedReference}){
    s.control_mode=mode;bool rejected=false;try{s.validate();}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
  }
  s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::ALeadsB;
  bool rejected=false;try{s.validate();}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
  std::cout<<cases<<" steady damping/position cases, zero-gain and three invalid-mode cases passed\n";
}
