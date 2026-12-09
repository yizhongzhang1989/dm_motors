// Offline contrast. Linked to the selected controller core, not a toy torque law.
#include "dm_motor_bilateral_control/known_free_targets.hpp"
#include "dm_motor_bilateral_control/ordinary_k20_research_profile.hpp"
#include "known_free_follower_legacy.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;
using surface_research::KnownFreeFollower;
void near(double a,double b){assert(std::abs(a-b)<1e-12);}
template<class F> void rejects(F f){bool rejected=false;try{f();}catch(const std::exception&){rejected=true;}assert(rejected);}
int main(){
 for(double gain:std::array<double,8>{{0.,19.,21.,99.,101.,-100.,INFINITY,NAN}})
  rejects([&]{KnownFreeFollower bad(-1,1,false,gain);});
 rejects([]{KnownFreeFollower bad(-1,1,true,100.);});
 unsigned parity=0,contacts=0,free=0,accepted=0,guarded=0;
 // Exact old arithmetic/state for all historical callers, including PI.
 for(bool pi:{false,true})for(int direction:{-1,1}){
  KnownFreeFollower current(-1,1,pi);legacy_surface_research::KnownFreeFollower old(-1,1,pi);
  for(int n=0;n<10000;++n){
   const double t=.002*n,e=.013*std::sin(7*t),qb=.97*std::sin(.4*t);
   const std::array<double,2> q{{e,qb}},o{{0,qb}},v{{.11*std::sin(t),.13*std::cos(t)}},s{{-.12,.12}};
   const auto a=current.update(t,q,o,v,s,.8,.25,direction);
   const auto b=old.update(t,q,o,v,s,.8,.25,direction);
   assert(a.contact_weight==b.contact_weight && a.error==b.error && a.integral==b.integral &&
     a.free_spring_b==b.free_spring_b && a.extra_ff==b.extra_ff && a.extra_velocity_a==b.extra_velocity_a);
   ++parity;
  }
 }
 for(double gain:{20.,100.})for(double k:{20.,35.,100.,200.,500.,1000.})
 for(double local:{.25,.5,1.5})for(double coupling:{0.,.25,.35})
 for(int direction:{-1,1})for(double recovery:{0.,.25,1.}){
  Settings s;s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::Bilateral;
  s.research_margin_064=true;s.stiffness=k;s.local_damping=local;s.coupling_damping=coupling;s.direction=direction;s.validate();
  std::array<Sample,2> samples{{{1.,.001,.02,0.,1},{1.,.99,-.01,0.,1}}};
  std::array<double,2> origin{{0.,.99}},v{{.02,-.01}};std::array<AxisLimits,2> limits{};
  CommonTimePositions common;common.time=1.;common.position={.001,.99};
  auto desired=shared_reference_targets(samples,origin,s);auto baseline=symmetric_targets(desired,samples,limits,s,recovery,{},common);
  KnownFreeFollower f(-1,1,false,gain);auto out=surface_research::known_free_targets(f,desired,samples,limits,s,recovery,{},common,origin,v);
  for(unsigned i=0;i<2;++i)assert(dm_motor::mit_frame(i+1,baseline.targets[i],limits[i].mapping).data==dm_motor::mit_frame(i+1,out.targets[i],limits[i].mapping).data);
  ++contacts;
 }
 // Wide fixed demand matrix includes intentional rejections, not just small motions.
 for(double gain:{20.,100.})for(double va:{-.49,-.1,0.,.1,.49})for(double vb:{-.49,-.1,0.,.1,.49})
 for(int direction:{-1,1})for(double e:{-.2,-.01,-.003,0.,.003,.01,.2})
 for(double recovery:{0.,.1,.5,1.})for(double qb:{0.,.95,.965,.98}){
  Settings s;s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::Bilateral;
  s.research_margin_064=true;s.research_native_lowpass=true;s.stiffness=20.;s.local_damping=.5;s.coupling_damping=.25;s.direction=direction;s.validate();
  std::array<Sample,2> samples{{{1.,e,va,0.,1},{1.,qb,vb,0.,1}}};
  std::array<double,2> origin{{0.,qb}},v{{va,vb}};std::array<AxisLimits,2> limits{};
  CommonTimePositions common;common.time=1.;common.position={e,qb};
  auto desired=shared_reference_targets(samples,origin,s);desired[0].t=-.2*va;desired[1].t=-.2*vb;
  KnownFreeFollower f(-1,1,false,gain);auto out=surface_research::known_free_targets(f,desired,samples,limits,s,recovery,{},common,origin,v);
  const double beta=f.contact_weight(qb),spring=.64*std::tanh(20.*e/.64),fs=.64*std::tanh(gain*e/.64);
  near(out.raw_torque[0],-beta*spring-.5*va-beta*.25*(va-direction*vb));
  near(out.raw_torque[1],direction*(beta*spring+(1-beta)*fs)-.5*vb-.25*(vb-direction*va));
  near(out.gain_scale,recovery);
  std::array<std::optional<t7_research::NativeFeedback>,2> native;
  bool safe=true;
  for(unsigned i=0;i<2;++i){
   native[i]=t7_research::NativeFeedback{samples[i],samples[i].position};
   auto d=dm_motor::decode_mit(dm_motor::mit_frame(i+1,out.targets[i],limits[i].mapping),limits[i].mapping);
   near(out.estimated_torque[i],d.kp*(d.p-samples[i].position)+d.kd*(d.v-samples[i].velocity)+d.t);
   assert(d.kp==0.);safe &= std::abs(out.estimated_torque[i])<=.8;
  }
  if(safe){auto admitted=ordinary_k20_research::native_estimates(out.targets,samples,limits,native);
   for(unsigned i=0;i<2;++i){near(admitted[i],out.estimated_torque[i]);}
   ++accepted;
  }else{rejects([&]{ordinary_k20_research::native_estimates(out.targets,samples,limits,native);});++guarded;}
  const auto saved=f.time();auto invalid=common;invalid.time+=.021;auto later=samples;later[0].time=later[1].time=invalid.time;
  rejects([&]{surface_research::known_free_targets(f,desired,later,limits,s,recovery,{},invalid,origin,v);});near(f.time(),saved);
  f.reset();near(f.time(),0.);near(f.integral(),0.);++free;
 }
 assert(guarded>0 && accepted>0);
 std::cout<<"legacy_exact="<<parity<<" contact_encoded_exact="<<contacts<<" demand_matrix="<<free
  <<" full_native_admitted="<<accepted<<" full_native_rejected="<<guarded<<"; fixed gain validation/clock rollback/reset passed\n";
}
