// Test the generated producer's real option, native encoding and trace paths.
// No ROS participant or hardware connection is started by this executable.
#define main loading_source_program_main
#include "plan_stream.cpp"
#undef main
#include <cassert>
#include <functional>

void reject(const std::function<void()>& f){bool failed=false;try{f();}catch(const std::exception&){failed=true;}assert(failed);}
Options parse(std::vector<std::string> a){std::vector<char*> p;for(auto& s:a)p.push_back(s.data());return options(p.size(),p.data());}
int main(){
  const std::string stem="/tmp/dm-velocity-source-test-"+std::to_string(getpid());
  std::vector<std::string> base{"producer","--plan",stem+".csv","--client","test-C","--commands",stem+".commands","--summary",stem+".summary"};
  assert(!parse(base).loading_velocity_servo);
  assert(!parse(base).loading_fast_reduction);
  auto orphan=base;orphan.insert(orphan.end(),{"--loading-fast-reduction","1"});reject([&]{parse(orphan);});
  auto args=base;args.insert(args.end(),{"--loading-velocity-servo","1"});reject([&]{parse(args);});
  base.insert(base.end(),{"--loading-epoch","1","--loading-a-source","test-A","--loading-a-token","A-token","--loading-c-token","C-token","--loading-trace",stem+".trace"});
  args=base;args.insert(args.end(),{"--loading-velocity-servo","1"});reject([&]{parse(args);});
  base.insert(base.end(),{"--loading-torque-probe","1"});
  assert(parse(base).loading_torque_probe && !parse(base).loading_velocity_servo);
  args=base;args.insert(args.end(),{"--loading-velocity-servo","true"});reject([&]{parse(args);});
  args=base;args.insert(args.end(),{"--loading-velocity-servo","1"});assert(parse(args).loading_velocity_servo);
  args.insert(args.end(),{"--loading-fast-reduction","true"});reject([&]{parse(args);});
  args.back()="1";assert(parse(args).loading_fast_reduction);
  args.back()="0";assert(!parse(args).loading_fast_reduction);
  args=base;args.insert(args.end(),{"--loading-velocity-servo","0"});assert(!parse(args).loading_velocity_servo);
  LoadingRow row;row.requested=.6;row.probe_enabled=true;row.progress.entered=true;
  std::ostringstream trace;write_loading_trace(trace,{row});assert(trace.str().find("velocity_servo")==std::string::npos);
  row.servo_enabled=true;row.servo_reference_position=1.25;row.servo_elapsed=4.2;
  row.servo.integral_state=-.3;row.servo.integral_before_handoff=.3;row.servo.reference_direction=-1;row.servo.reversal=true;
  trace.str("");write_loading_trace(trace,{row});
  for(const char* token:{"\"velocity_servo\":{\"enabled\":true","\"reference_position\":1.25","\"reference_direction\":-1","\"reversal\":true","\"integral_before_handoff\":"})assert(trace.str().find(token)!=std::string::npos);
  assert(trace.str().find("\"fast_reduction\":false")!=std::string::npos);
  row.servo_fast_reduction=true;trace.str("");write_loading_trace(trace,{row});
  assert(trace.str().find("\"fast_reduction\":true")!=std::string::npos);
  rig_plan::Target t{};t.position=1.25;t.velocity=0.;t.kp=0.;t.kd=327.5*5./4095.;t.torque=.6;
  auto frame=native_frame(t,true);auto decoded=LoadingCache::decode(frame);
  assert(decoded.kp==0. && decoded.kd==327.*5./4095. && std::abs(decoded.torque-.6)<20./4095.);
  reject([&]{native_frame(t,false);});
  std::cout<<"velocity producer selection, original P0/D327 encoding and handoff trace checks passed\n";
}
