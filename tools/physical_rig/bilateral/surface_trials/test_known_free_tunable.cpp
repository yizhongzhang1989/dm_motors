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
int main(){
  unsigned cases=0,contact=0,legacy=0;
  for(double k:{20.,50.,75.,100.,200.,300.,500.,750.,1000.})
  for(double b:{.25,.5,1.})for(double d:{0.,.15,.25,.35}){
    auto s=setting(k,b,d);profile::validate_requested(s,shape(k),500.,profile::known_free_tunable_profile);
    near(native_gains(s).kd,2*d+b-.2);
    for(double qb:{-.99,-.965,0.,.965,.99})for(double va:{-.45,-.05,.0,.05,.45})
    for(double vb:{-.45,-.05,0.,.05,.45})for(double scale:{0.,.25,1.}){
      const auto o=calculate(s,qb,va,vb,.002,scale);
      if(qb==0.){
        near(o.raw_torque[0],-b*va);
        const double brake=slave_overrun_brake(va+50./4095.,vb+50./4095.,1,100./4095.);
        near(o.raw_torque[1],.64*std::tanh(20.*.002/.64)-b*vb-d*(vb-va)+brake);
      }else if(std::abs(qb)>=.98)++contact;
      ++cases;
    }
  }
  // The old profile cannot inherit the new range through a flag mismatch.
  auto old=setting();old.research_known_free_tunable=false;
  profile::validate_requested(old,shape(20.),500.,profile::own_lowpass_profile);
  for(double k:{50.,200.,1000.}){auto s=old;s.stiffness=k;rejects([&]{s.validate();});}
  for(double b:{.25,1.}){auto s=old;s.local_damping=b;rejects([&]{s.validate();});}
  rejects([&]{profile::validate_requested(setting(),shape(20.),500.,profile::own_lowpass_profile);});
  rejects([&]{profile::validate_requested(old,shape(20.),500.,profile::known_free_tunable_profile);});
  for(double k:std::array<double,4>{19.,1000.01,INFINITY,NAN}){auto s=setting();s.stiffness=k;rejects([&]{s.validate();});}
  for(double b:std::array<double,3>{.249,1.501,NAN}){auto s=setting();s.local_damping=b;rejects([&]{s.validate();});}
  for(double d:std::array<double,3>{-.001,.351,NAN}){auto s=setting();s.coupling_damping=d;rejects([&]{s.validate();});}
  auto bad=setting();bad.research_overrun_range=false;rejects([&]{bad.validate();});
  bad=setting();bad.research_native_lowpass=false;rejects([&]{bad.validate();});
  // Old and new selectors produce exactly equal encoded pairs at baseline.
  for(double qb:{-.99,-.965,0.,.965,.99})for(double va:{-.2,0.,.2})for(double vb:{-.2,0.,.2}){
    auto a=calculate(old,qb,va,vb,.004,1.);auto b=calculate(setting(),qb,va,vb,.004,1.);
    for(unsigned i=0;i<2;++i){auto mapping=AxisLimits{}.mapping;mapping.v=50.;
      assert(dm_motor::mit_frame(i+1,a.targets[i],mapping).data==dm_motor::mit_frame(i+1,b.targets[i],mapping).data);}
    ++legacy;
  }
  // Requested damping controls change their intended steady components.
  auto baseline=calculate(setting(),0.,.05,.02,.002,1.);
  auto local=calculate(setting(20.,.25,.25),0.,.05,.02,.002,1.);
  auto coupling=calculate(setting(20.,.5,.15),0.,.05,.02,.002,1.);
  near(local.raw_torque[0]-baseline.raw_torque[0],.25*.05);
  near(local.raw_torque[1]-baseline.raw_torque[1],.25*.02);
  near(coupling.raw_torque[0]-baseline.raw_torque[0],0.);
  near(coupling.raw_torque[1]-baseline.raw_torque[1],.1*(.02-.05));
  // Exercise the actual selected response and zero-start helper, rather than
  // treating a parameter readback or unfiltered K*error as a contact proof.
  unsigned shaped=0;
  for(double k:{20.,50.,75.,100.,200.,300.,500.,750.,1000.})for(double face:{-.99,.99}){
    auto s=setting(k);auto response=SpringResponse::selected_overrun_range(k);
    surface_research::KnownFreeFollower follower(-1.,1.,false);
    std::array<AxisLimits,2> limits{};for(auto &axis:limits)axis.mapping.v=50.;
    std::array<double,2> origins{{0.,face}};Output last;
    const unsigned steps=static_cast<unsigned>(std::ceil(10*overrun_range::tau(k)/.002))+1;
    for(unsigned i=0;i<=steps;++i){
      const double t=i*.002,error=i? .0002:0.;
      std::array<Sample,2> samples{{{t,error,0.,0.,i+1},{t,face,0.,0.,i+1}}};
      CommonTimePositions common;common.time=t;common.position={error,face};
      auto desired=shared_reference_targets(samples,origins,s);
      desired=surface_research::zero_start_reference(response,desired,common,s);
      last=surface_research::known_free_targets(follower,desired,samples,limits,s,1.,{},common,origins,{0.,0.});
      assert(std::abs(last.raw_torque[0])<.64 && std::abs(last.raw_torque[1])<.64);
    }
    const double expected=.64*std::tanh(k*.0002/.64);
    near(last.raw_torque[0],-expected,1e-5);near(last.raw_torque[1],expected,1e-5);
    ++shaped;
  }
  std::cout<<"encoded_cases="<<cases<<" contact_parity="<<contact<<" legacy_baseline="<<legacy
           <<" shaped_contact_steps="<<shaped
           <<"; damping controls, profile isolation, native guard rejection passed\n";
}
