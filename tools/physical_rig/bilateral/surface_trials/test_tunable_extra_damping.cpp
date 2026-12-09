#include "test_tunable_extra_support.hpp"
#include <iomanip>
#include <string>

unsigned native_rejections=0;
Output extra_case(const Settings&s,double qb,double va,double vb,double e,double scale,bool trace=false) {
  std::array<Sample,2> latest{{{1.,e,va,0.,1},{1.,qb,vb,0.,1}}};
  std::array<AxisLimits,2> limits{};for(auto& a:limits)a.mapping.v=50.;
  std::array<double,2> origins{{0.,qb}};CommonTimePositions common;common.time=1.;common.position={e,qb};
  auto desired=shared_reference_targets(latest,origins,s);desired[0].t=-.2*va;desired[1].t=-.2*vb;
  surface_research::KnownFreeFollower helper(-1.,1.,false,40.);
  const auto out=surface_research::known_free_targets(helper,desired,latest,limits,s,scale,{},common,origins,{va,vb});
  auto symmetric=symmetric_targets(desired,latest,limits,s,scale,{},common);
  near(out.targets[0].kd,(s.local_damping+2*s.coupling_damping-.2)*scale);
  near(out.targets[1].kd,(s.local_damping+2*s.coupling_damping+.3)*scale);
  std::array<std::optional<t7_research::NativeFeedback>,2> nf;
  for(unsigned a=0;a<2;++a) {
    const auto frame=dm_motor::mit_frame(a+1,out.targets[a],limits[a].mapping);
    const auto d=dm_motor::decode_mit(frame,limits[a].mapping);
    near(out.estimated_torque[a],d.kd*(d.v-latest[a].velocity)+d.t);
    if(std::abs(qb)>=.98)assert(frame.data==dm_motor::mit_frame(a+1,symmetric.targets[a],limits[a].mapping).data);
    nf[a]=t7_research::NativeFeedback{latest[a],latest[a].position};
    if(trace){for(auto byte:frame.data)std::cout<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(byte);std::cout<<' ';}
  }
  if(trace)std::cout<<std::hexfloat<<out.raw_torque[0]<<' '<<out.raw_torque[1]<<'\n';
  if(std::abs(out.estimated_torque[0])>.8||std::abs(out.estimated_torque[1])>.8){
    rejects([&]{profile::native_estimates(out.targets,latest,limits,nf);});++native_rejections;
  }else(void)profile::native_estimates(out.targets,latest,limits,nf);
  if(qb==0.) {
    near(out.raw_torque[0],-s.local_damping*va);
    const double brake=slave_overrun_brake(va+50./4095.,vb+50./4095.,1,100./4095.);
    near(out.raw_torque[1],.64*std::tanh(40.*e/.64)-(s.local_damping+.5)*vb-s.coupling_damping*(vb-va)+brake);
  }
  return out;
}

int main(int argc,char**argv) {
  if(argc==2&&std::string(argv[1])=="baseline") {
    auto s=setting();s.research_free_slave_damping=true;s.validate();
    for(double qb:{-.99,-.965,0.,.965,.99})for(double va:{-.45,0.,.45})for(double vb:{-.45,0.,.45})
    for(double e:{-.02,0.,.002,.02})for(double scale:{0.,.25,1.})extra_case(s,qb,va,vb,e,scale,true);
    return 0;
  }
  unsigned cases=0,settings_count=0;
  for(double k:{20.,20.001,34.999,35.,35.001,50.,75.,99.999,100.,100.001,150.,199.999,200.,200.001,300.,499.999,500.,500.001,750.,999.999,1000.})
  for(double b:{.25,.5,1.,1.5})for(double d:{0.,.15,.25,.35}) {
    auto s=setting(k,b,d);s.research_free_slave_damping=true;
    profile::validate_requested(s,shape(k),500.,profile::known_free_tunable_profile);++settings_count;
    near(native_gains_for_axis(s,0).kd,b+2*d-.2);near(native_gains_for_axis(s,1).kd,b+2*d+.3);
    for(double qb:{-.99,-.965,0.,.965,.99})for(double va:{-.45,0.,.45})for(double vb:{-.45,0.,.45})
    for(double e:{-.002,0.,.002})for(double scale:{0.,.25,1.}){extra_case(s,qb,va,vb,e,scale);++cases;}
  }
  for(double k:std::array<double,5>{19.999,1000.001,-INFINITY,INFINITY,NAN}){auto s=setting(k);s.research_free_slave_damping=true;rejects([&]{s.validate();});}
  for(double b:std::array<double,4>{.249999,1.500001,INFINITY,NAN}){auto s=setting(20.,b);s.research_free_slave_damping=true;rejects([&]{s.validate();});}
  for(double d:std::array<double,4>{-.000001,.350001,INFINITY,NAN}){auto s=setting(20.,.5,d);s.research_free_slave_damping=true;rejects([&]{s.validate();});}
  auto good=setting();good.research_free_slave_damping=true;
  auto bad=good;bad.research_known_free_tunable=false;rejects([&]{bad.validate();});
  bad=good;bad.research_native_lowpass=false;rejects([&]{bad.validate();});
  bad=good;bad.research_margin_064=false;rejects([&]{bad.validate();});
  bad=good;bad.friction_compensation_enabled=true;rejects([&]{bad.validate();});
  bad=good;bad.max_torque=.8;rejects([&]{bad.validate();});
  rejects([&]{profile::validate_requested(good,shape(20.),500.,profile::own_lowpass_profile);});
  rejects([&]{native_gains_for_axis(good,2);});
  auto higher=setting(20.,.5,.35);higher.research_free_slave_damping=true;
  near(native_gains_for_axis(higher,0).kd,1.);near(native_gains_for_axis(higher,1).kd,1.5);
  const auto base=extra_case(good,0.,.05,.02,.002,1.);
  const auto damped=extra_case(higher,0.,.05,.02,.002,1.);
  near(damped.raw_torque[0],base.raw_torque[0]);near(damped.raw_torque[1]-base.raw_torque[1],.1*(.05-.02));
  unsigned shaped=0;
  for(double k:{20.,50.,75.,100.,200.,300.,500.,750.,1000.})for(double face:{-.99,.99}) {
    auto s=setting(k);s.research_free_slave_damping=true;
    auto response=SpringResponse::selected_overrun_range(k);surface_research::KnownFreeFollower helper(-1.,1.,false,40.);
    std::array<AxisLimits,2> limits{};for(auto& a:limits)a.mapping.v=50.;
    std::array<double,2> origins{{0.,face}};Output last;
    const unsigned steps=unsigned(std::ceil(10*overrun_range::tau(k)/.002))+1;
    for(unsigned i=0;i<=steps;++i) {
      double t=i*.002,e=i?.0002:0.;std::array<Sample,2> samples{{{t,e,0.,0.,i+1},{t,face,0.,0.,i+1}}};
      CommonTimePositions common;common.time=t;common.position={e,face};
      auto desired=shared_reference_targets(samples,origins,s);desired=surface_research::zero_start_reference(response,desired,common,s);
      last=surface_research::known_free_targets(helper,desired,samples,limits,s,1.,{},common,origins,{0.,0.});
    }
    double expected=.64*std::tanh(k*.0002/.64);near(last.raw_torque[0],-expected,1e-5);near(last.raw_torque[1],expected,1e-5);++shaped;
  }
  assert(native_rejections>0);
  std::cout<<"extraB_free40_settings="<<settings_count<<" encoded_cases="<<cases<<" native_rejections="<<native_rejections<<" shaped_contacts="<<shaped<<"; parameter boundaries/profile isolation and damping controls passed\n";
}
