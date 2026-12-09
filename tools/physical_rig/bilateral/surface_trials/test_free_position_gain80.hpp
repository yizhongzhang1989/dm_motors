// Included by the one compiled actual-input replay executable.
#include "dm_motor_bilateral_control/free_position_gain80.hpp"

inline void test_free_position_gain80() {
  using namespace surface_research;
  FreePositionGain80Profile good{true,true,true,true,true,true,true,true,.1};
  validate_free_position_gain80(80.,good);
  for (int i=0;i<8;++i) {
    auto bad=good;
    bool* flags[]={&bad.enabled,&bad.tunable,&bad.extra_b_damping,&bad.leader_velocity,
                   &bad.rest_unloading,&bad.master_zero_effort,&bad.slave_effort_budget,&bad.net_unloading};
    *flags[i]=false;rejects([&]{validate_free_position_gain80(80.,bad);});
  }
  for(double residual:{0.,.05,.11,std::numeric_limits<double>::quiet_NaN()}) {
    auto bad=good;bad.master_residual_damping=residual;
    rejects([&]{validate_free_position_gain80(80.,bad);});
  }
  auto make=[](double gain=80.) {
    return KnownFreeFollower(-1.,1.,false,gain,FreeVelocityReference::Leader,true,.009581867596068605);
  };
  for(double gain:{-1.,0.,39.,60.,79.,81.,1000.,std::numeric_limits<double>::quiet_NaN()})
    rejects([&]{(void)make(gain);});
  rejects([&]{KnownFreeFollower h(-1.,1.,true,80.,FreeVelocityReference::Leader,true);});
  rejects([&]{KnownFreeFollower h(-1.,1.,false,80.,FreeVelocityReference::Common,true);});
  rejects([&]{KnownFreeFollower h(-1.,1.,false,80.,FreeVelocityReference::CouplingLeader,true);});
  rejects([&]{KnownFreeFollower h(-1.,1.,false,80.,FreeVelocityReference::Leader,false);});
  // Original admission behavior and exact 20/40 helper evolution are retained.
  for(double gain:{20.,40.}) {
    const auto velocity=gain==20.?FreeVelocityReference::Common:FreeVelocityReference::Leader;
    const bool rest=gain==40.;
    OriginalKnownFreeFollower old(-1.,1.,false,gain,velocity,rest);
    KnownFreeFollower current(-1.,1.,false,gain,velocity,rest);
    for(unsigned i=0;i<300;++i) {
      const double t=1.+i*.002,q=.002*std::sin(i*.1);
      const auto a=old.update(t,{q,0.},{0.,0.},{.01,-.01},{.2,-.2},1.7,.35,1);
      const auto b=current.update(t,{q,0.},{0.,0.},{.01,-.01},{.2,-.2},1.7,.35,1);
      assert(a.free_spring_b==b.free_spring_b&&a.extra_ff==b.extra_ff&&
             a.extra_velocity_a==b.extra_velocity_a&&a.free_rest_scale==b.free_rest_scale);
    }
  }
  // Clock failure must leave this added gain's existing state unchanged.
  auto h=make();h.update(1.,{.002,0.},{0.,0.},{0.,0.},{0.,0.},1.7,.35,1);
  const auto saved=h;
  rejects([&]{h.update(.99,{.002,0.},{0.,0.},{0.,0.},{0.,0.},1.7,.35,1);});
  rejects([&]{h.update(1.03,{.002,0.},{0.,0.},{0.,0.},{0.,0.},1.7,.35,1);});
  rejects([&]{h.update(1.,{.003,0.},{0.,0.},{0.,0.},{0.,0.},1.7,.35,1);});
  assert(h.time()==saved.time()&&h.free_rest_scale()==saved.free_rest_scale());
  h.reset();auto fresh=make();
  auto a=h.update(2.,{.002,0.},{0.,0.},{0.,0.},{0.,0.},1.7,.35,1);
  auto b=fresh.update(2.,{.002,0.},{0.,0.},{0.,0.},{0.,0.},1.7,.35,1);
  assert(a.extra_ff==b.extra_ff&&a.free_rest_scale==b.free_rest_scale);
  // Boundary continuity is checked on the actual blend, without state carry
  // between unrelated synthetic poses.
  for(double edge:{-1.+.009581867596068605,-1.+.039581867596068605,.95,.98}) {
    auto l=make(),r=make();
    near(l.contact_weight(edge-1e-8),r.contact_weight(edge+1e-8),1e-5);
  }
  size_t pairs=0,unsafe=0,full=0,partial=0,free=0;
  for(double k:{20.,200.,1000.})for(double qb:{-1.001,-.99,-.975,-.96,-.95,0.,.95,.965,.98,1.001})
  for(double error:{-.04,-.005,0.,.005,.04})for(double va:{-.3,0.,.3})for(double vb:{-.3,0.,.3})for(double scale:{.25,1.}) {
    auto s=setting(k,1.2,.35);s.research_free_slave_damping=true;s.validate();
    std::array<AxisLimits,2> limits{};for(auto& x:limits)x.mapping.v=50.;
    std::array<Sample,2> samples{{{1.,error,va,0.,1},{1.,qb,vb,0.,1}}};
    std::array<double,2> origins{{0.,qb}},velocity{{va,vb}};
    CommonTimePositions common;common.time=1.;common.position={error,qb};
    auto desired=shared_reference_targets(samples,origins,s);desired[0].t=-.2*va;desired[1].t=-.2*vb;
    OriginalKnownFreeFollower original(-1.,1.,false,40.,FreeVelocityReference::Leader,true,.009581867596068605);
    auto legacy=make(40.),candidate=make();
    auto old=original_known_free_targets(original,desired,samples,limits,s,scale,{},common,origins,velocity,true,true,.1*scale);
    auto same=known_free_targets(legacy,desired,samples,limits,s,scale,{},common,origins,velocity,true,true,.1*scale);
    auto after=known_free_targets(candidate,desired,samples,limits,s,scale,{},common,origins,velocity,true,true,.1*scale);
    const double weight=candidate.contact_weight(qb);
    if(weight==1.)++full;else if(weight==0.)++free;else ++partial;
    for(unsigned axis=0;axis<2;++axis) {
      const auto f=dm_motor::mit_frame(axis+1,old.targets[axis],limits[axis].mapping).data;
      assert(f==dm_motor::mit_frame(axis+1,same.targets[axis],limits[axis].mapping).data);
      if(axis==0||weight==1.)assert(f==dm_motor::mit_frame(axis+1,after.targets[axis],limits[axis].mapping).data);
    }
    if(weight<1.)assert(std::abs(after.estimated_torque[1])+20./4095.<=.64+.16*weight+1e-12);
    std::array<std::optional<t7_research::NativeFeedback>,2> native;
    for(unsigned axis=0;axis<2;++axis)native[axis]=t7_research::NativeFeedback{samples[axis],samples[axis].position};
    if(std::abs(after.estimated_torque[0])<=.8&&std::abs(after.estimated_torque[1])<=.8)
      (void)profile::native_estimates(after.targets,samples,limits,native);
    else {rejects([&]{profile::native_estimates(after.targets,samples,limits,native);});++unsafe;}
    ++pairs;
  }
  assert(full&&partial&&free);
  std::cout<<"{\"synthetic_pairs\":"<<pairs<<",\"unsafe_rejected\":"<<unsafe
           <<",\"full_contact_pairs\":"<<full<<",\"partial_contact_pairs\":"<<partial
           <<",\"free_pairs\":"<<free<<",\"original20_40_pairs\":600,\"passed\":true}\n";
}
