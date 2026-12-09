#define main existing_tunable_checks
#include "test_known_free_tunable.cpp"
#undef main

int main() {
  unsigned cases=0,rejected_envelopes=0;
  for(int direction:{-1,1})for(double qa:{-.03,-.002,0.,.002,.03})
  for(double va:{-.45,-.02,0.,.02,.45})for(double vb:{-.45,-.02,0.,.02,.45})
  for(double scale:{0.,.25,1.}) {
    auto base=setting();base.direction=direction;
    auto changed=base;changed.research_free_slave_damping=true;changed.validate();
    std::array<Sample,2> latest{{{1.,qa,va,0.,1},{1.,0.,vb,0.,1}}};
    std::array<AxisLimits,2> limits{};for(auto& axis:limits)axis.mapping.v=50.;
    std::array<double,2> origins{};CommonTimePositions common;common.time=1.;common.position={qa,0.};
    auto calculate=[&](const Settings& s) {
      auto desired=shared_reference_targets(latest,origins,s);desired[0].t=-.2*va;desired[1].t=-.2*vb;
      surface_research::KnownFreeFollower helper(-1.,1.,false);
      return surface_research::known_free_targets(helper,desired,latest,limits,s,scale,{},common,origins,{va,vb});
    };
    const auto a=calculate(base),b=calculate(changed);
    assert(dm_motor::mit_frame(1,a.targets[0],limits[0].mapping).data==dm_motor::mit_frame(1,b.targets[0],limits[0].mapping).data);
    near(b.raw_torque[1]-a.raw_torque[1],-.5*vb);
    near(b.targets[0].kd,.8*scale);near(b.targets[1].kd,1.3*scale);
    std::array<std::optional<t7_research::NativeFeedback>,2> nf;
    for(unsigned i=0;i<2;++i) {
      const auto decoded=dm_motor::decode_mit(dm_motor::mit_frame(i+1,b.targets[i],limits[i].mapping),limits[i].mapping);
      near(b.estimated_torque[i],decoded.kd*(decoded.v-latest[i].velocity)+decoded.t);
      nf[i]=t7_research::NativeFeedback{latest[i],latest[i].position};
    }
    if(std::abs(b.estimated_torque[0])>.8 || std::abs(b.estimated_torque[1])>.8) {
      rejects([&]{profile::native_estimates(b.targets,latest,limits,nf);});++rejected_envelopes;
    } else (void)profile::native_estimates(b.targets,latest,limits,nf);
    ++cases;
  }
  auto good=setting();good.research_free_slave_damping=true;
  for(double k:{50.,200.,1000.}){auto s=good;s.stiffness=k;rejects([&]{s.validate();});}
  auto bad=good;bad.local_damping=1.;rejects([&]{bad.validate();});
  bad=good;bad.coupling_damping=.15;rejects([&]{bad.validate();});
  bad=good;bad.research_known_free_tunable=false;rejects([&]{bad.validate();});
  bad=good;bad.research_native_lowpass=false;rejects([&]{bad.validate();});
  bad=good;bad.friction_compensation_enabled=true;rejects([&]{bad.validate();});
  bad=good;bad.max_torque=.8;rejects([&]{bad.validate();});
  rejects([&]{native_gains_for_axis(good,2);});
  std::cout<<cases<<" fixed extra-B damping codec/native checks; "<<rejected_envelopes<<" unsafe pairs rejected\n";
}
