// Linked to the isolated candidate's actual controller core and codec.
#include "dm_motor_bilateral_control/known_free_targets.hpp"
#include "dm_motor_bilateral_control/ordinary_k20_research_profile.hpp"
#include "dm_motor_bilateral_control/slave_overrun_brake.hpp"
#include "dm_motor_bilateral_control/zero_start_spring.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;
namespace profile=ordinary_k20_research;
void near(double a,double b,double tol=1e-11){if(!(std::abs(a-b)<tol)){std::cerr<<"near failed: "<<a<<" versus "<<b<<" difference="<<a-b<<'\n';std::abort();}}
template<class F>void rejects(F f){bool caught=false;try{f();}catch(const std::exception&){caught=true;}assert(caught);}
Settings setting(double k=20.,double b=.5,double d=.25){
  Settings s;s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::Bilateral;
  s.stiffness=k;s.local_damping=b;s.coupling_damping=d;s.friction_compensation_fraction=0.;
  s.research_known_free_tunable=true;s.research_native_lowpass=true;s.research_margin_064=true;
  s.research_overrun_range=true;s.research_slave_overrun_brake=true;return s;
}
profile::Shape shape(double k){return {overrun_range::high(k)/k,overrun_range::tau(k),0.,.02,1.,.08};}
Output calculate(const Settings&s,double qb,double va,double vb,double error,double scale){
  std::array<Sample,2> samples{{{1.,error,va,0.,1},{1.,qb,vb,0.,1}}};
  std::array<AxisLimits,2> limits{};std::array<double,2> origins{{0.,qb}};
  for(auto &axis:limits)axis.mapping.v=50.;
  CommonTimePositions common;common.time=1.;common.position={error,qb};
  auto desired=shared_reference_targets(samples,origins,s);
  desired[0].t=-.2*va;desired[1].t=-.2*vb; // Exact steady lowpass reference.
  surface_research::KnownFreeFollower helper(-1.,1.,false);
  auto output=surface_research::known_free_targets(helper,desired,samples,limits,s,scale,{},common,origins,{va,vb});
  auto original=symmetric_targets(desired,samples,limits,s,scale,{},common);
  if(std::abs(qb)>=.98){
    for(unsigned a=0;a<2;++a)
      assert(dm_motor::mit_frame(a+1,output.targets[a],limits[a].mapping).data==
             dm_motor::mit_frame(a+1,original.targets[a],limits[a].mapping).data);
  }
  for(unsigned a=0;a<2;++a){
    const auto decoded=dm_motor::decode_mit(dm_motor::mit_frame(a+1,output.targets[a],limits[a].mapping),limits[a].mapping);
    assert(decoded.kp==0.);near(output.estimated_torque[a],decoded.kd*(decoded.v-samples[a].velocity)+decoded.t);
  }
  // The prepublication native envelope rejects the whole pair, never clips.
  std::array<std::optional<t7_research::NativeFeedback>,2> native;
  for(unsigned a=0;a<2;++a)native[a]=t7_research::NativeFeedback{samples[a],samples[a].position};
  const bool within=std::abs(output.estimated_torque[0])<=.8 && std::abs(output.estimated_torque[1])<=.8;
  if(within){auto admitted=profile::native_estimates(output.targets,samples,limits,native);
    for(unsigned a=0;a<2;++a)near(admitted[a],output.estimated_torque[a]);
  }else rejects([&]{profile::native_estimates(output.targets,samples,limits,native);});
  return output;
}
