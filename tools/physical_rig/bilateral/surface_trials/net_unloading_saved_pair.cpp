// Replay accepted observations through the current linked core and old net law.
// No plant simulation, ROS node, or hardware control.
#include "test_tunable_extra_support.hpp"
#include "dm_motor_bilateral_control/own_lowpass_damping_reference.hpp"
#include <fstream>
#include <iomanip>
int main(int argc,char**argv) {
  assert(argc==3);std::ifstream in(argv[1]);std::ofstream out(argv[2]);assert(in&&out);
  out<<std::setprecision(17);
  std::array<double,2> origins{};in>>origins[0]>>origins[1];
  auto s=setting(200.,.5,.35);s.research_free_slave_damping=true;s.validate();
  auto baseline=SpringResponse::selected_overrun_range(200.),candidate=baseline;
  candidate.select_net_unloading_memory(true);
  std::array<AxisLimits,2> limits{};for(auto&a:limits)a.mapping.v=50.;
  std::array<PeerVelocityFilter,2> peer;
  std::array<surface_research::OwnLowpassDampingReference,2> own;
  surface_research::KnownFreeFollower original_free(-334.6834718193886,-328.99126610741183,false,40.),new_free=original_free;
  size_t index,count=0,unsafe=0,changed=0;double dispatch,maxerror=0.,maxnative=0.;
  out<<"index,dispatch,common,error,old_memory,new_memory,play,old_spring_A,new_spring_A,old_ff_A,new_ff_A,old_ff_B,new_ff_B,old_native_A,new_native_A,old_native_B,new_native_B,changed_A,changed_B,admitted\n";
  while(in>>index>>dispatch) {
    CommonTimePositions common;in>>common.time>>common.position[0]>>common.position[1]>>common.bracket_gap[0]>>common.bracket_gap[1]>>common.latest_age[0]>>common.latest_age[1];
    std::array<Sample,2> latest{};std::array<dm_motor::Command,2> actual{};
    for(unsigned a=0;a<2;++a)in>>latest[a].time>>latest[a].position>>latest[a].velocity>>latest[a].torque>>latest[a].sequence>>actual[a].p>>actual[a].v>>actual[a].kp>>actual[a].kd>>actual[a].t;
    assert(in&&index==count+1);auto filtered=latest;std::array<double,2> velocity{},ff{};
    for(unsigned a=0;a<2;++a){const double centered=std::clamp(latest[a].velocity+50./4095.,-50.,50.);filtered[a].velocity=velocity[a]=peer[a].update(centered,latest[a].time);ff[a]=own[a].update(latest[a].time,centered);}
    auto desired=shared_reference_targets(filtered,origins,s);for(unsigned a=0;a<2;++a)desired[a].t=ff[a];
    const double error=(common.position[0]-desired[0].p)-(common.position[1]-desired[1].p);
    auto old_desired=surface_research::zero_start_reference(baseline,desired,common,s);
    auto new_desired=surface_research::zero_start_reference(candidate,desired,common,s);
    assert(original_free.contact_weight(common.position[1])==1.);
    const auto before=surface_research::known_free_targets(original_free,old_desired,latest,limits,s,1.,{},common,origins,velocity);
    const auto after=surface_research::known_free_targets(new_free,new_desired,latest,limits,s,1.,{},common,origins,velocity);
    std::array<bool,2> change{};bool admitted=true;
    for(unsigned a=0;a<2;++a) {
      const auto &got=before.targets[a], &want=actual[a];
      const double err=std::max({std::abs(got.p-want.p),std::abs(got.v-want.v),std::abs(got.kp-want.kp),std::abs(got.kd-want.kd),std::abs(got.t-want.t)});
      maxerror=std::max(maxerror,err);
      if(err>1e-10){std::cerr<<std::setprecision(17)<<"baseline mismatch row="<<index<<" axis="<<a+1<<" error="<<err<<" ff="<<got.t<<" expected="<<want.t<<" v="<<got.v<<" expected="<<want.v<<'\n';return 2;}
      assert(dm_motor::mit_frame(a+1,got,limits[a].mapping).data==dm_motor::mit_frame(a+1,want,limits[a].mapping).data);
      change[a]=dm_motor::mit_frame(a+1,after.targets[a],limits[a].mapping).data!=dm_motor::mit_frame(a+1,want,limits[a].mapping).data;
      changed+=change[a];maxnative=std::max(maxnative,std::abs(after.estimated_torque[a]));
      admitted&=std::abs(after.estimated_torque[a])<=.8;
    }
    std::array<std::optional<t7_research::NativeFeedback>,2> native;
    for(unsigned a=0;a<2;++a)native[a]=t7_research::NativeFeedback{latest[a],latest[a].position};
    if(admitted)(void)profile::native_estimates(after.targets,latest,limits,native);
    else{rejects([&]{profile::native_estimates(after.targets,latest,limits,native);});++unsafe;}
    out<<index<<','<<dispatch<<','<<common.time<<','<<error<<','<<baseline.filtered()<<','<<candidate.filtered()<<','<<candidate.net_unloading_play()<<','<<before.coupling_torque[0]<<','<<after.coupling_torque[0]<<','<<actual[0].t<<','<<after.targets[0].t<<','<<actual[1].t<<','<<after.targets[1].t<<','<<before.estimated_torque[0]<<','<<after.estimated_torque[0]<<','<<before.estimated_torque[1]<<','<<after.estimated_torque[1]<<','<<change[0]<<','<<change[1]<<','<<admitted<<'\n';++count;
  }
  assert(in.eof()&&count>15000);out.close();assert(out);
  std::cout<<std::setprecision(17)<<"{\"baseline_pairs\":"<<count<<",\"maximum_request_error\":"<<maxerror<<",\"changed_axis_targets\":"<<changed<<",\"rejected_pairs\":"<<unsafe<<",\"maximum_counterfactual_native\":"<<maxnative<<",\"hardware_admission\":false}\n";
}
