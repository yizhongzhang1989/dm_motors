#pragma once
// Included by the one diagnostic executable, alongside the exact controller core.
#include "baseline_known_free_targets.hpp"
inline void test_motion_gated_own_damping() {
  using Gate=surface_research::MotionGatedOwnDamping;
  // Causal startup, irregular clocks, duplicate/rejected observations and stop.
  for (double direction:{-1.,1.}) {
    Gate g;double t=1.;g.update(t,0.,-329.);
    for (int i=1;i<=200;++i) {
      t+=(i%3+1)*.001;
      g.update(t,direction*.02*(t-1.),-329.+direction*.02*(t-1.));
      near(g.step().own_velocity,direction*.02,1e-8);
      if (t<1.100-1e-12) assert(!g.step().motion_proven);
      if (t>1.102) assert(g.step().motion_proven);
    }
    const double qa=direction*.02*(t-1.),qb=-329.+qa;
    auto old=g;g.update(t,qa,qb);assert(g.time()==old.time());
    rejects([&]{g.update(t,qa+.001,qb);});
    rejects([&]{g.update(t,qa,qb+.001);});
    rejects([&]{g.update(t-.001,qa,qb);});
    rejects([&]{g.update(t+.021,qa,qb);});
    rejects([&]{g.update(t+.002,std::numeric_limits<double>::quiet_NaN(),qb);});
    rejects([&]{g.update(t+.002,qa,std::numeric_limits<double>::infinity());});
    assert(g.time()==old.time());near(g.step().own_velocity,old.step().own_velocity);
    for (int i=1;i<=60;++i)g.update(t+i*.002,qa,qb);
    assert(!g.step().motion_proven);near(g.step().own_velocity,0.);
    const double tr=t+.120;
    for (int i=1;i<=60;++i)g.update(tr+i*.002,qa-direction*.02*i*.002,qb-direction*.02*i*.002);
    assert(g.step().motion_proven);near(g.step().own_velocity,-direction*.02,1e-8);
    g.reset();assert(g.time()==0. && !g.step().motion_proven);
    g.update(100.,40.,70.);near(g.step().own_velocity,0.);
  }
  // Less than the original two native position codes cannot authorize motion.
  Gate subcode;
  for(int i=0;i<100;++i)subcode.update(i*.002,i*.002*Gate::motion/.2,0.);
  assert(!subcode.step().motion_proven);
  // Resource bound rejection is transactional, too.
  Gate dense;dense.update(0.,0.,0.);
  for(int i=1;i<128;++i)dense.update(i*.0001,i*.00001,i*.00001);
  const auto dense_time=dense.time();rejects([&]{dense.update(.0128,.00128,.00128);});
  assert(dense.time()==dense_time);

  size_t pairs=0,active=0,full_contact=0,gate_off=0,rejections=0;
  for(double k:{20.,200.,1000.})for(double local:{.25,.8,1.5})
  for(double coupling:{0.,.15,.35})for(int direction:{-1,1})
  for(int axis_direction:{-1,1})for(double region:{0.,.99})
  for(double recovery:{0.,.4,1.}) {
    auto s=setting(k,local,coupling);s.direction=direction;
    s.research_free_slave_damping=true;s.validate();
    std::array<AxisLimits,2> lim{};for(auto &a:lim)a.mapping.v=50.;
    lim[1].direction=axis_direction;
    const std::array<double,2> origins{0.,region};
    surface_research::KnownFreeFollower original(-1.,1.,false,40.,surface_research::FreeVelocityReference::Leader,true),candidate=original;
    for(int i=0;i<150;++i) {
      const double t=1.+i*.002;
      // Motion followed by complete rest, including nonzero quantized velocity.
      const double travel=.02*std::min(i,85)*.002;
      std::array<Sample,2> latest{{{t,travel,.01221001221,0.,unsigned(i+1)},
        {t,region+direction*travel,-.01221001221,0.,unsigned(i+1)}}};
      CommonTimePositions common;common.time=t;common.position={latest[0].position,latest[1].position};
      auto desired=shared_reference_targets(latest,origins,s);
      const auto before=surface_research::baseline_known_free_targets(original,desired,latest,lim,s,recovery,{},common,origins,{.02,direction*.02},true,true,.1);
      const auto after=surface_research::known_free_targets(candidate,desired,latest,lim,s,recovery,{},common,origins,{.02,direction*.02},true,true,.1);
      const auto st=candidate.own_damping().step();const double weight=candidate.contact_weight(common.position[1]);
      assert(original.free_rest_scale()==candidate.free_rest_scale());
      for(int a=0;a<2;++a) {
        const auto frame=[&](const dm_motor::Command &v){return dm_motor::mit_frame(a+1,{lim[a].direction*(v.p-lim[a].offset),lim[a].direction*v.v,v.kp,v.kd,lim[a].direction*v.t},lim[a].mapping);};
        if(a==0 || !st.active || weight==1.)assert(frame(before.targets[a]).data==frame(after.targets[a]).data);
        const auto decoded=dm_motor::decode_mit(frame(after.targets[a]),lim[a].mapping);
        near(after.estimated_torque[a],lim[a].direction*(decoded.kd*(decoded.v-lim[a].direction*latest[a].velocity)+decoded.t));
        assert(decoded.kp==0. && decoded.kd>=0.);
      }
      if(st.active) {
        ++active;assert(weight==0. && st.motion_proven);
        assert(st.transferred<=.4*candidate.free_rest_scale()*recovery+1e-12);
        assert(std::abs(after.estimated_torque[1])+20./4095.<=.64+1e-12);
        if(st.budgeted)assert(st.before*st.after>=0 && std::abs(st.after)<=std::abs(st.before));
        const auto old_native=dm_motor::decode_mit(dm_motor::mit_frame(2,{lim[1].direction*(before.targets[1].p-lim[1].offset),lim[1].direction*before.targets[1].v,0.,before.targets[1].kd,lim[1].direction*before.targets[1].t},lim[1].mapping),lim[1].mapping);
        const auto new_native=dm_motor::decode_mit(dm_motor::mit_frame(2,{lim[1].direction*(after.targets[1].p-lim[1].offset),lim[1].direction*after.targets[1].v,0.,after.targets[1].kd,lim[1].direction*after.targets[1].t},lim[1].mapping),lim[1].mapping);
        near(old_native.kd-new_native.kd,st.transferred);
        assert(new_native.kd+1e-12>=old_native.kd-.4);
        // Ideal DC own damping and leader-reference term are preserved to half
        // a feedforward code, except when the unchanged budget must intervene.
        if(!st.budgeted)near(new_native.kd*new_native.v+new_native.t,
          old_native.kd*old_native.v+old_native.t-st.transferred*lim[1].direction*st.own_velocity,10./4095.+1e-12);
      }else ++gate_off;
      if(weight==1.)++full_contact;
      const auto frozen=candidate;
      auto bad=common;bad.time=t+.001;bad.position[0]+=.001;
      auto newer=latest;for(auto &x:newer)x.time=t+.001;
      rejects([&]{surface_research::known_free_targets(candidate,desired,newer,lim,s,-1.,{},bad,origins,{.02,direction*.02},true,true,.1);});
      assert(candidate.own_damping().time()==frozen.own_damping().time());
      assert(candidate.free_rest_scale()==frozen.free_rest_scale());++rejections;
      if(i==149)assert(!st.active);++pairs;
    }
    candidate.reset();assert(candidate.own_damping().time()==0.);
  }
  assert(active>0 && full_contact>0 && gate_off>0);
  // A proposal can pass the original encoding but fail after the new history
  // update. An abrupt in-range position jump requires unrepresentable new FF;
  // the complete pair must reject without committing either helper history.
  {
    auto s=setting(1000.,1.2,.35);s.research_free_slave_damping=true;
    std::array<AxisLimits,2> lim{};for(auto &a:lim)a.mapping.v=50.;
    surface_research::KnownFreeFollower h(-1.,1.,false,40.,surface_research::FreeVelocityReference::Leader,false);
    const std::array<double,2> origins{.9,.9};
    for(int i=0;i<60;++i){
      const double t=1.+i*.002,q=.9+i*.00004;
      std::array<Sample,2> latest{{{t,q,0.,0.,unsigned(i+1)},{t,q,0.,0.,unsigned(i+1)}}};
      CommonTimePositions common;common.time=t;common.position={q,q};
      auto d=shared_reference_targets(latest,origins,s);
      surface_research::known_free_targets(h,d,latest,lim,s,1.,{},common,origins,{0.,0.},true,true,.1);
    }
    const auto frozen=h;
    std::array<Sample,2> latest{{{1.120,-.9,0.,0.,61},{1.120,-.9,0.,0.,61}}};
    CommonTimePositions common;common.time=1.120;common.position={-.9,-.9};
    auto d=shared_reference_targets(latest,origins,s);auto baseline=h;
    surface_research::baseline_known_free_targets(baseline,d,latest,lim,s,1.,{},common,origins,{0.,0.},true,true,.1);
    rejects([&]{surface_research::known_free_targets(h,d,latest,lim,s,1.,{},common,origins,{0.,0.},true,true,.1);});
    assert(h.time()==frozen.time() && h.own_damping().time()==frozen.own_damping().time());
    near(h.own_damping().step().own_velocity,frozen.own_damping().step().own_velocity);
    ++rejections;
  }
  std::cout<<"{\"passed\":true,\"integration_pairs\":"<<pairs
    <<",\"active_pairs\":"<<active<<",\"full_contact_pairs\":"<<full_contact
    <<",\"gate_off_pairs\":"<<gate_off<<",\"rejected_pair_transactions\":"<<rejections
    <<",\"hardware_admission\":false}\n";
}
