#include "finite_loading_inputs.hpp"
#include <functional>
#include <iostream>
#include <limits>
#include <vector>
using Cache=surface_research::FiniteLoadingSnapshotCache;
namespace {
void check(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
const Cache::Binding binding{42,"bilateral_test","identify_test","token_A","token_C"};
Cache::Event event(uint64_t dispatch,unsigned id=1) {
  Cache::Event e;
  e.delivery=1000000000+dispatch*1000000;e.epoch=42;e.dispatch=dispatch;
  e.submitted=e.delivery-300000;e.selected=e.delivery-200000;
  e.send_started=e.delivery-150000;e.completed=e.delivery-100000;
  e.token=id==1?binding.a_token:binding.c_token;
  e.client_name="/motor_"+std::to_string(id)+"/motor_controller";
  e.origin=0;e.active=true;e.can_id=id;e.length=8;
  // p=32767, v=2047, kp=164, kd=327, FF=2047. Full effort is
  // deliberately different from context.feedforward below.
  e.bytes={127,255,127,240,164,20,119,255};
  auto& c=e.context;c.present=true;c.absolute_position_valid=true;
  c.source_id=id==1?binding.a_source:binding.c_source;c.publisher_id="publisher"+std::to_string(id);
  c.lifecycle=5;c.source_sequence=dispatch;c.accepted_steady=e.delivery-500000;
  c.valid_until_steady=e.delivery+30000000;c.source_stamp_ns=2000000000+dispatch*1000000;
  c.motor_id=id;c.mapping_p=12.5;c.mapping_v=50.;c.mapping_t=10.;
  c.position=0.;c.velocity=0.;c.kp=20.;c.kd=.4;c.feedforward=.1;
  c.feedback_received_steady=e.delivery-600000;c.feedback_count=dispatch;
  c.prepared_steady=e.delivery-400000;c.feedback_position=-.010;
  c.feedback_absolute_position=10.+c.feedback_position;c.feedback_velocity=.001;
  return e;
}
Cache warm() {
  Cache cache(binding);
  for(uint64_t d=1;d<=252;++d)cache.observe(event(d,d%2?1:3),1000);
  check(cache.ready(event(252).delivery),"continuous stream ready");
  cache.arm(event(252).delivery);cache.start(event(252).delivery);
  return cache;
}
void rejects(const std::function<void(Cache::Event&)>& mutation) {
  auto cache=warm();auto e=event(253);mutation(e);bool rejected=false;
  try{cache.observe(e,1000);}catch(const std::runtime_error&){rejected=true;}
  check(rejected && cache.failed(),"fault must latch");
  try{cache.pair(e.delivery);throw std::logic_error("fault yielded pair");}
  catch(const std::runtime_error&){}
}
}
int main(){try {
  auto c=warm();auto pair=c.pair(event(252).delivery);
  check(pair.a.event.dispatch==251 && pair.c.event.dispatch==252,"latest per-axis pair");
  const double expected=(164.*500./4095.)*((32767.*25./65535.-12.5)+.010)+
    (327.*5./4095.)*((2047.*100./4095.-50.)-.001)+(2047.*20./4095.-10.);
  check(std::abs(pair.a.full_input-expected)<1e-14,"full encoded effort, not request FF");
  check(std::abs(pair.a.full_input-.1)>.01,"fixture separates feedforward and full effort");
  auto changed=event(253);changed.context.feedback_position=.001;
  c.observe(changed,1000);auto next=c.pair(changed.delivery);
  check(pair.a.event.context.feedback_position==-.010 && next.a.event.context.feedback_position==.001,
    "previous returned snapshot immutable");
  auto duplicate=event(254);duplicate.context=changed.context;duplicate.can_id=1;
  duplicate.token=binding.a_token;duplicate.client_name=changed.client_name;
  duplicate.context.prepared_steady=duplicate.submitted-1;
  duplicate.bytes[7]--; // Actual FF residual may change with identical request/sample.
  c.observe(duplicate,1000);check(c.pair(duplicate.delivery).a.full_input!=next.a.full_input,"sent residual retained");
  const std::vector<std::function<void(Cache::Event&)>> faults={
    [](auto& e){e.epoch++;},[](auto& e){e.dispatch++;},[](auto& e){e.dispatch=252;},
    [](auto& e){e.delivery=e.completed-1;},[](auto& e){e.selected=e.completed+1;},
    [](auto& e){e.token="foreign";},[](auto& e){e.client_name="foreign";},
    [](auto& e){e.context.source_id="foreign";},[](auto& e){e.context.publisher_id="foreign";},
    [](auto& e){e.context.lifecycle++;},[](auto& e){e.context.held=true;},
    [](auto& e){e.context.session_id="held";},[](auto& e){e.context.absolute_position_valid=false;},
    [](auto& e){e.context.mapping_t=20.;},[](auto& e){e.context.feedback_count=250;},
    [](auto& e){e.context.feedback_position=std::numeric_limits<double>::quiet_NaN();},
    [](auto& e){e.context.feedback_received_steady=e.context.prepared_steady+1;},
    [](auto& e){e.context.valid_until_steady=e.completed-1;},
    [](auto& e){e.context.source_sequence=250;},[](auto& e){e.context.present=false;},
    [](auto& e){e.origin=1;},[](auto& e){e.active=false;},[](auto& e){e.fd=true;},
    [](auto& e){e.channel=1;},[](auto& e){e.length=7;},
    [](auto& e){auto p=event(251);e.context.feedback_count=p.context.feedback_count;
      e.context.feedback_received_steady=p.context.feedback_received_steady;e.context.feedback_position+=.001;},
    [](auto& e){e.can_id=0x7ff;e.context.present=false;e.bytes={1,0,0xcc,0,0,0,0,0};},
    [](auto& e){e.can_id=0x7ff;e.context.present=false;e.bytes={1,0,0x33,81,0,0,0,1};}
  };
  for(const auto& f:faults)rejects(f);
  {auto x=warm();auto e=event(253,3);e.context.source_sequence=1001;
   bool bad=false;try{x.observe(e,1000);}catch(const std::runtime_error&){bad=true;}check(bad,"future C sequence");}
  {auto x=warm();auto e=event(253);e.context.feedback_position=1.;x.observe(e,1000);
   bool bad=false;try{x.pair(e.delivery);}catch(const std::runtime_error&){bad=true;}check(bad,"full-effort envelope");}
  {auto x=warm();bool bad=false;try{x.pair(event(252).delivery+20000001);}catch(const std::runtime_error&){bad=true;}
   check(bad && x.failed(),"stale pair latches");}
  {Cache x(binding);for(uint64_t d=1;d<=252;++d)x.observe(event(d),1000);
   x.observe(event(254),1000);check(x.warmup_gaps()==1 && !x.ready(event(254).delivery),"warmup gap restarts readiness");
   for(uint64_t d=255;d<=505;++d)x.observe(event(d),1000);
   check(x.ready(event(505).delivery),"warmup can recover before arm");}
  {auto x=warm();auto e=event(253);e.context.present=false;e.can_id=0x7ff;e.bytes={1,0,0x33,81,0,0,0,0};
   x.observe(e,1000);check(x.pair(e.delivery).a.event.dispatch==251,"readonly query does not replace native snapshot");}
  {Cache x(binding);x.observe(event(1),1000);auto e=event(253);e.dispatch=2;x.observe(e,1000);
   check(!x.ready(e.delivery),"time hole without numerical gap cannot establish readiness");}
  std::cout<<"PASS full native effort, causal immutable pairs, warmup, "<<faults.size()
           <<" identity/clock/order faults, stale/future/effort faults and readonly queries\n";
  return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
