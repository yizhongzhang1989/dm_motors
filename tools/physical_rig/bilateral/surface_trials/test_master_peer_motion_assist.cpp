// Test the copied candidate helper and its interaction with the actual core.
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <master_peer_motion_assist.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;
void near(double a,double b){assert(std::abs(a-b)<1e-12);}
template<class F> void rejects(F f){bool bad=false;try{f();}catch(const std::invalid_argument&){bad=true;}assert(bad);}
int main(){
  unsigned cases=0,encoded=0;
  const double eps=1e-7;
  const double slope=(surface_research::master_peer_motion_assist(.02+eps,1)[0]-surface_research::master_peer_motion_assist(.02-eps,1)[0])/(2*eps);
  assert(slope>0. && slope<.017);
  const double zero_slope=(surface_research::master_peer_motion_assist(eps,1)[0]-surface_research::master_peer_motion_assist(-eps,1)[0])/(2*eps);
  assert(std::abs(zero_slope-12.)<1e-8);
  for(int direction:{-1,1}){
    near(surface_research::master_peer_motion_assist(0.,direction)[0],0.);
    for(double v:{-.5,-.02,-.005,-.001,0.,.001,.005,.02,.5}){
      auto extra=surface_research::master_peer_motion_assist(v,direction);
      near(extra[1],0.);assert(std::abs(extra[0])<=.06);
      near(extra[0],-surface_research::master_peer_motion_assist(-v,direction)[0]);
      near(extra[0],-surface_research::master_peer_motion_assist(v,-direction)[0]);
      assert(extra[0]*direction*v>=0.);
    }
  }
  for(double invalid:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()})
    rejects([&]{surface_research::master_peer_motion_assist(invalid,1);});
  for(int invalid:{-2,0,2})rejects([&]{surface_research::master_peer_motion_assist(0.,invalid);});
  for(double k:{20.,500.,1000.})for(double b:{.25,.4,.65,1.5})for(double d:{0.,.3,.35})
  for(int direction:{-1,1})for(double va:{-.2,0.,.2})for(double vb:{-.15,0.,.15}){
    Settings s;s.control_mode=ControlMode::DifferentialTorque;s.direction=direction;
    s.research_cross_velocity_only=true;s.stiffness=k;s.local_damping=b;s.coupling_damping=d;
    std::array<Sample,2> samples{{{1.,.01,va,0.,1},{1.,0.,vb,0.,1}}};
    auto desired=shared_reference_targets(samples,{0.,0.},s);
    const auto extra=surface_research::master_peer_motion_assist(vb,direction);
    desired[0].t+=extra[0];const auto gains=native_gains(s);
    near(gains.kp,0.);near(gains.kd,b+d);
    const double fa=-b*va-d*(va-direction*vb)+extra[0],fb=-b*vb-d*(vb-direction*va);
    std::array<AxisLimits,2> limits{};
    for(int native_direction:{-1,1})for(double recovery:{0.,.25,1.})for(double budget:{0.,.3}){
      limits[1].direction=native_direction;s.max_torque=budget;
      const auto out=symmetric_targets(desired,samples,limits,s,recovery);
      for(size_t i=0;i<2;++i){near(out.targets[i].kd,gains.kd*out.gain_scale);assert(std::isfinite(out.estimated_torque[i]));if(budget>0)assert(std::abs(out.estimated_torque[i])<=budget+1e-9);}
      near(out.friction_torque[0],extra[0]*recovery);near(out.friction_torque[1],0.);
      const double spring=.64*std::tanh(-k*.01/.64);
      near(out.raw_torque[0],spring+fa);near(out.raw_torque[1],-direction*spring+fb);++encoded;
    }
    ++cases;
  }
  std::cout<<cases<<" core cases, "<<encoded<<" encoded recovery/budget cases; zero/direction/bound and 6 invalid-input checks passed\n";
}
