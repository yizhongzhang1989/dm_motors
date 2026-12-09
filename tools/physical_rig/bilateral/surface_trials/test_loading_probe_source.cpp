// Exercise the exact producer option and target encoding functions without
// starting ROS or publishing any messages.
#define main loading_source_program_main
#include "plan_stream.cpp"
#undef main
#include <cassert>
#include <functional>

void must_reject(const std::function<void()>& f) {
  bool rejected=false;
  try { f(); } catch(const std::exception&) { rejected=true; }
  assert(rejected);
}
Options parse_options(std::vector<std::string> args) {
  std::vector<char*> argv;
  for(auto& arg:args) argv.push_back(arg.data());
  return options(static_cast<int>(argv.size()),argv.data());
}
int main() {
  rig_plan::Target target{};
  target.position=0.; target.velocity=0.;
  // Plan requests use bin centers; an exact lower bin edge can round down
  // through the producer's intentionally floor-based native encoder.
  target.kp=164.5*500./4095.; target.kd=327.5*5./4095.; target.torque=.3;
  const auto original=native_frame(target);
  assert(LoadingCache::decode(original).kp==164.*500./4095.);
  must_reject([&]{native_frame(target,true);});
  target.kp=0.;must_reject([&]{native_frame(target);});
  const auto diagnostic=native_frame(target,true);
  assert((diagnostic[3]&15)==0 && diagnostic[4]==0);
  auto stripped=original;stripped[3]&=240;stripped[4]=0;
  assert(stripped==diagnostic); // Only the explicitly permitted P bits change.
  target.kd=.5;must_reject([&]{native_frame(target,true);});
  target.kd=327.5*5./4095.; target.velocity=.1;
  must_reject([&]{native_frame(target,true);});

  const std::string stem="/tmp/dm-loading-option-test-"+std::to_string(getpid());
  const std::vector<std::string> base{"producer","--plan",stem+".csv","--client","test-C",
    "--commands",stem+".commands","--summary",stem+".summary"};
  assert(!parse_options(base).loading_torque_probe);
  auto args=base;args.insert(args.end(),{"--loading-torque-probe","1"});
  must_reject([&]{parse_options(args);}); // Selection alone cannot bypass source binding.
  args=base;args.insert(args.end(),{"--loading-torque-probe","true"});
  must_reject([&]{parse_options(args);});
  args=base;args.insert(args.end(),{"--loading-epoch","1","--loading-a-source","test-A",
    "--loading-a-token","A-token","--loading-c-token","C-token","--loading-trace",stem+".trace"});
  assert(parse_options(args).adaptive() && !parse_options(args).loading_torque_probe);
  args.insert(args.end(),{"--loading-torque-probe","1"});
  assert(parse_options(args).loading_torque_probe);

  // Diagnostic trace must distinguish the actual published request from the
  // old amplitude calculation and expose the exact permission evidence.
  LoadingRow row;row.requested=.38;row.adapted.requested=.3;
  row.probe_enabled=true;row.progress.entered=true;row.progress.entry_elapsed=1.512;
  row.progress.distinct_pairs=5;row.progress.span=.008;
  std::ostringstream trace;write_loading_trace(trace,{row});
  assert(trace.str().find("\"requested\":0.38")!=std::string::npos);
  assert(trace.str().find("\"amplitude_requested\":0.299")!=std::string::npos);
  assert(trace.str().find("\"native_kp_code\":0")!=std::string::npos);
  row.probe_enabled=false;trace.str("");write_loading_trace(trace,{row});
  assert(trace.str().find("torque_probe")==std::string::npos);
  std::cout<<"producer encoding, selection and diagnostic trace checks passed\n";
}
