#include "dm_motor_bilateral_control/free_direct_leader_reference.hpp"
inline void test_free_direct_leader_reference() {
  using namespace surface_research;
  FreeDirectLeaderProfile good{true,true,true,true,true,true,true,true,40.,.1};
  validate_free_direct_leader(true,good);
  for(int i=0;i<8;++i) {
    auto bad=good;bool* flags[]={&bad.enabled,&bad.tunable,&bad.extra_b_damping,&bad.leader_velocity,&bad.rest_unloading,&bad.master_zero_effort,&bad.slave_effort_budget,&bad.net_unloading};
    *flags[i]=false;rejects([&]{validate_free_direct_leader(true,bad);});validate_free_direct_leader(false,bad);
  }
  for(double value:{0.,20.,80.,std::numeric_limits<double>::quiet_NaN()}) {
    auto bad=good;bad.gain=value;rejects([&]{validate_free_direct_leader(true,bad);});
  }
  for(double value:{0.,.05,.11,std::numeric_limits<double>::quiet_NaN()}) {
    auto bad=good;bad.master_residual_damping=value;rejects([&]{validate_free_direct_leader(true,bad);});
  }
  for(int direction:{-1,1})for(double raw:{-50.,-.3,0.,.3,50.})for(double filtered:{-.1,0.,.1})for(double rest:{0.,.25,1.}) {
    const double center=std::clamp(raw+direction*50./4095.,-50.,50.);
    const double result=rest_blended_direct_leader(filtered,raw,50.,direction,rest);
    near(result,filtered+rest*(center-filtered),1e-14);
    assert(rest!=0.||result==filtered);
  }
  for(double value:{-.01,1.01,std::numeric_limits<double>::quiet_NaN()})rejects([&]{rest_blended_direct_leader(0.,0.,50.,1,value);});
  rejects([&]{rest_blended_direct_leader(0.,0.,0.,1,1.);});
  rejects([&]{rest_blended_direct_leader(0.,0.,50.,0,1.);});
  rejects([&]{rest_blended_direct_leader(std::numeric_limits<double>::infinity(),0.,50.,1,1.);});
  // Original helper and default-disabled candidate reproduce the old behavior.
  for(double gain:{20.,40.}) {
    auto velocity=gain==20.?FreeVelocityReference::Common:FreeVelocityReference::Leader;bool rest=gain==40.;
    OriginalKnownFreeFollower old(-1.,1.,false,gain,velocity,rest);KnownFreeFollower current(-1.,1.,false,gain,velocity,rest);
    for(unsigned i=0;i<300;++i) {
      double t=1.+i*.002,q=.002*std::sin(i*.1);
      auto a=old.update(t,{q,0.},{0.,0.},{.01,-.01},{.2,-.2},1.7,.35,1);
      auto b=current.update(t,{q,0.},{0.,0.},{.01,-.01},{.2,-.2},1.7,.35,1);
      assert(a.free_spring_b==b.free_spring_b&&a.extra_ff==b.extra_ff&&a.extra_velocity_a==b.extra_velocity_a&&a.free_rest_scale==b.free_rest_scale);
    }
  }
  auto make=[](){return KnownFreeFollower(-1.,1.,false,40.,FreeVelocityReference::Leader,true,.009581867596068605);};
  auto h=make();h.update(1.,{.002,0.},{0.,0.},{0.,0.},{0.,0.},1.7,.35,1);auto saved=h;
  rejects([&]{h.update(.99,{.002,0.},{0.,0.},{0.,0.},{0.,0.},1.7,.35,1);});
  rejects([&]{h.update(1.03,{.002,0.},{0.,0.},{0.,0.},{0.,0.},1.7,.35,1);});
  rejects([&]{h.update(1.,{.003,0.},{0.,0.},{0.,0.},{0.,0.},1.7,.35,1);});
  assert(h.time()==saved.time()&&h.free_rest_scale()==saved.free_rest_scale());h.reset();assert(h.time()==0.&&h.free_rest_scale()==1.);
  for(double edge:{-1.+.009581867596068605,-1.+.039581867596068605,.95,.98})near(h.contact_weight(edge-1e-8),h.contact_weight(edge+1e-8),1e-5);
  size_t pairs=0,unsafe=0,full=0,partial=0,free=0,changed=0;
  for(double k:{20.,200.,1000.})for(int direction:{-1,1})for(double qb:{-1.001,-.99,-.975,-.96,-.95,0.,.95,.965,.98,1.001})
  for(double error:{-.04,-.005,0.,.005,.04})for(double va:{-.3,0.,.3})for(double vb:{-.3,0.,.3})for(double scale:{.25,1.}) {
    auto s=setting(k,1.2,.35);s.research_free_slave_damping=true;s.direction=direction;s.validate();
    std::array<AxisLimits,2> limits{};for(auto& x:limits)x.mapping.v=50.;
    std::array<Sample,2> samples{{{1.,error,va-50./4095.,0.,1},{1.,qb,vb-50./4095.,0.,1}}};
    std::array<double,2> origins{{0.,qb}},velocity{{va*.25,vb*.25}};auto filtered=samples;filtered[0].velocity=velocity[0];filtered[1].velocity=velocity[1];
    CommonTimePositions common;common.time=1.;common.position={error,qb};auto desired=shared_reference_targets(filtered,origins,s);desired[0].t=-.2*va;desired[1].t=-.2*vb;
    OriginalKnownFreeFollower original(-1.,1.,false,40.,FreeVelocityReference::Leader,true,.009581867596068605);auto legacy=make(),candidate=make();
    auto old=original_known_free_targets(original,desired,samples,limits,s,scale,{},common,origins,velocity,true,true,.1);
    auto same=known_free_targets(legacy,desired,samples,limits,s,scale,{},common,origins,velocity,true,true,.1,false);
    auto after=known_free_targets(candidate,desired,samples,limits,s,scale,{},common,origins,velocity,true,true,.1,true);
    const double weight=candidate.contact_weight(qb);if(weight==1.)++full;else if(weight==0.)++free;else ++partial;
    for(unsigned axis=0;axis<2;++axis) {
      auto f=dm_motor::mit_frame(axis+1,old.targets[axis],limits[axis].mapping).data;assert(f==dm_motor::mit_frame(axis+1,same.targets[axis],limits[axis].mapping).data);
      auto g=dm_motor::mit_frame(axis+1,after.targets[axis],limits[axis].mapping).data;if(axis==0||weight==1.)assert(f==g);else changed+=(f!=g);
    }
    if(weight<1.)assert(std::abs(after.estimated_torque[1])+20./4095.<=.64+.16*weight+1e-12);
    std::array<std::optional<t7_research::NativeFeedback>,2> native;for(unsigned axis=0;axis<2;++axis)native[axis]=t7_research::NativeFeedback{samples[axis],samples[axis].position};
    if(std::abs(after.estimated_torque[0])<=.8&&std::abs(after.estimated_torque[1])<=.8)(void)profile::native_estimates(after.targets,samples,limits,native);
    else{rejects([&]{profile::native_estimates(after.targets,samples,limits,native);});++unsafe;}++pairs;
  }
  // Exercise actual pending rest detector with quiet positions but nonzero velocity observation.
  auto s=setting(1000.,1.2,.35);s.research_free_slave_damping=true;std::array<AxisLimits,2> limits{};for(auto&x:limits)x.mapping.v=50.;auto old=make(),candidate=make();size_t resting=0;
  for(unsigned i=0;i<1500;++i) {
    double t=1.+i*.002;std::array<Sample,2> latest{{{t,0.,.05,0.,i+1},{t,0.,-.01221001221,0.,i+1}}};std::array<double,2> origins{{0.,0.}},velocity{{.01,0.}};CommonTimePositions common;common.time=t;common.position={0.,0.};auto desired=shared_reference_targets(latest,origins,s);
    auto a=known_free_targets(old,desired,latest,limits,s,1.,{},common,origins,velocity,true,true,.1,false);auto b=known_free_targets(candidate,desired,latest,limits,s,1.,{},common,origins,velocity,true,true,.1,true);
    assert(old.free_rest_scale()==candidate.free_rest_scale());assert(dm_motor::mit_frame(1,a.targets[0],limits[0].mapping).data==dm_motor::mit_frame(1,b.targets[0],limits[0].mapping).data);
    if(i>1000){assert(dm_motor::mit_frame(2,a.targets[1],limits[1].mapping).data==dm_motor::mit_frame(2,b.targets[1],limits[1].mapping).data);++resting;}
  }
  assert(full&&partial&&free&&changed&&resting);
  std::cout<<"{\"synthetic_pairs\":"<<pairs<<",\"unsafe_rejected\":"<<unsafe<<",\"full_contact_pairs\":"<<full<<",\"partial_contact_pairs\":"<<partial<<",\"free_pairs\":"<<free<<",\"changed_partial_free\":"<<changed<<",\"original20_40_pairs\":600,\"rest_evolution_pairs\":1500,\"resting_byte_equal_pairs\":"<<resting<<",\"passed\":true}\n";
}
