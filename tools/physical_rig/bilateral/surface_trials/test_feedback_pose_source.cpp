// Actual production parser, plan validator, raw reader and native encoder.
// The production main is included but no ROS initialization is called.
#define main feedback_pose_production_main
#include "plan_stream.cpp"
#undef main
#include <functional>
#include "dm_motor_control/core.hpp"
int main(){
  unsigned checks=0;const auto check=[&](bool x){++checks;if(!x)throw std::runtime_error("pose source check "+std::to_string(checks));};
  const auto reject=[&](const std::function<void()>& f){bool hit=false;try{f();}catch(const std::exception&){hit=true;}check(hit);};
  setenv("ROS_DOMAIN_ID","0",1);setenv("ROS_LOCALHOST_ONLY","0",1);
  const std::string stem="/tmp/pose-source-check-"+std::to_string(getpid());
  const std::vector<std::string> base={"source","--plan",stem+".csv","--client","pose-C","--commands",stem+".commands","--summary",stem+".summary","--guard-epoch","1","--guard-token","C-token","--physical-fixed-c-endpoint","1"};
  auto args=base;args.insert(args.end(),{"--feedback-pose-preparation","1","--pose-a-token","A-token","--pose-trace",stem+".trace","--pose-original-a","5","--pose-original-c","8"});
  const auto parse=[&](std::vector<std::string> fields){std::vector<char*> argv;for(auto& s:fields)argv.push_back(s.data());return options(argv.size(),argv.data());};
  const auto selected=parse(args);check(selected.feedback_pose_preparation&&selected.pose_original_a==5&&selected.pose_original_c==8);
  auto bad=base;bad.insert(bad.end(),{"--feedback-pose-preparation","1"});reject([&]{parse(bad);});
  bad=base;bad.insert(bad.end(),{"--pose-original-a","5"});reject([&]{parse(bad);});
  bad=args;bad.insert(bad.end(),{"--bounded-unloaded-return","1"});reject([&]{parse(bad);});
  bad=args;bad.insert(bad.end(),{"--pose-original-c","7"});reject([&]{parse(bad);});
  for(const auto& change:std::vector<std::pair<std::string,std::string>>{{"--pose-a-token","C-token"},{"--pose-original-a","nan"},{"--pose-original-c","12.6"},{"--pose-trace",stem+".commands"},{"--feedback-pose-preparation","2"},{"--physical-fixed-c-endpoint","0"}}){
    bad=args;auto found=std::find(bad.begin(),bad.end(),change.first);*(found+1)=change.second;reject([&]{parse(bad);});
  }
  rig_plan::Plan plan;plan.duration=7;
  for(unsigned i=0;i<=3500;++i)plan.axes[3].push_back({i/500.,{pose::center(51000),0,pose::gain(82,500),pose::gain(2457,5),0}});
  validate_pose_plan(plan);check(plan.sample(3,7).kp==0);
  auto wrong=plan;wrong.duration=26;reject([&]{validate_pose_plan(wrong);});
  wrong=plan;wrong.axes[1]=wrong.axes[3];reject([&]{validate_pose_plan(wrong);});
  wrong=plan;wrong.axes[3][10].target.position+=pose::bin;reject([&]{validate_pose_plan(wrong);});
  wrong=plan;wrong.axes[3][10].target.kd=pose::gain(1638,5);reject([&]{validate_pose_plan(wrong);});
  using Frame=can_bus::msg::Frame;
  Frame frame;frame.can_id=0;frame.length=8;frame.data={1,0xaf,0xc8,0x7f,0xf7,0xff,25,25};frame.received_steady=100000000000ULL;
  auto raw=pose::raw_feedback(frame,1);check(raw&&raw->data[0]==1&&raw->status==0&&std::abs(raw->native_position-pose::native(45000))<1e-12);
  reject([&]{pose::raw_feedback(frame,3);});auto corrupt=frame;corrupt.fd=true;reject([&]{pose::raw_feedback(corrupt,1);});
  corrupt=frame;corrupt.data[0]=0x21;reject([&]{pose::raw_feedback(corrupt,1);});
  corrupt=frame;corrupt.data[1]=0;corrupt.data[2]=0x33;check(!pose::raw_feedback(corrupt,1));
  // Every generated request, including the ramp's low gain codes, must encode
  // to precisely the codes used by the deterministic component.
  pose::Observation observations;
  const auto add=[&](unsigned i){const auto ns=100000000000ULL+i*2000000ULL;observations.a.observe({ns,45000,0,25,25,0});observations.c.observe({ns,51000,1,25,25,0});return ns*1e-9;};
  const auto go=add(0);pose::Controller control(go,pose::native(45000),pose::native(51000),observations,pose::center(51000));bool complete=false;
  for(unsigned i=0;i<800;++i){const double now=i?add(i):go;const auto p=control.propose(now,observations);
    if(p.done){control.commit(p);complete=true;break;}
    const auto wire=dm_motor::mit_frame(3,{p.position,0,p.kp,p.kd,0},{12.5,50.,10.}).data;
    check(((int(wire[0])<<8)|wire[1])==p.position_code);
    check((((wire[3]&15)<<8)|wire[4])==p.p_code);
    check(((wire[5]<<4)|(wire[6]>>4))==p.d_code);
    control.commit(p);
  }
  check(complete);std::cout<<checks<<" actual pose parser/plan/raw/encoding checks passed\n";
}
