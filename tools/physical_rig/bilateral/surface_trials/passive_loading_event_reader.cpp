// Finite, subscription-only timing probe. No motor control publisher/client.
// Measures two input streams with wait-driven, bounded round-robin takes.
// Source-event samples are produced only when the latest C feedback changes.
// A separate500Hz heartbeat retains availability/outage observations.
// It does not implement an online controller or qualify active workload timing.
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/wait_set.hpp>
#include <dm_motor_interfaces/msg/motor_feedback.hpp>
#include <can_bus/msg/tx_completion.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {
using Feedback=dm_motor_interfaces::msg::MotorFeedback;
using Completion=can_bus::msg::TxCompletion;
uint64_t ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
void require(bool valid,const char* message) {if(!valid)throw std::runtime_error(message);}
std::string json_quote(const std::string& value) {
  std::ostringstream s;s<<'"';
  for(unsigned char c:value) {
    if(c=='"'||c=='\\')s<<'\\'<<c;
    else if(c<32)s<<"\\u"<<std::hex<<std::setw(4)<<std::setfill('0')<<unsigned(c);
    else s<<c;
  }
  s<<'"';return s.str();
}
std::string frame_hex(const std::array<uint8_t,8>& data) {
  std::ostringstream s;s<<std::hex<<std::setfill('0');
  for(auto v:data)s<<std::setw(2)<<unsigned(v);
  return s.str();
}
struct FeedbackRow {uint64_t at,count;double received,native,absolute,velocity;};
struct TxRow {uint64_t at,completed,dispatch;uint32_t can_id;std::array<uint8_t,8> data;};
struct PollRow {uint64_t at,work,feedback_count,dispatch;double feedback_age;uint64_t tx_age;unsigned takes;};
struct Quantiles {double minimum{},p50{},p95{},p99{},maximum{};};
Quantiles quantiles(std::vector<double> v) {
  if(v.empty())return {};
  std::sort(v.begin(),v.end());
  const auto at=[&](double f){return v[static_cast<size_t>(std::llround((v.size()-1)*f))];};
  return {v.front(),at(.5),at(.95),at(.99),v.back()};
}
void write_quantiles(std::ostream& s,const Quantiles& q) {
  s<<"{\"min\":"<<q.minimum<<",\"p50\":"<<q.p50<<",\"p95\":"<<q.p95
   <<",\"p99\":"<<q.p99<<",\"max\":"<<q.maximum<<'}';
}
}

int main(int argc,char**argv) {
  if(argc!=3){std::cerr<<"output-directory expected-epoch\n";return 2;}
  const std::filesystem::path out=argv[1];
  uint64_t epoch=0;
  try {
    const std::string text=argv[2];size_t used=0;epoch=std::stoull(text,&used);
    require(used==text.size()&&epoch>0,"invalid expected epoch");
    require(std::filesystem::is_directory(out),"output directory must already exist");
    for(const auto* name:{"feedback.csv","tx.csv","source-samples.csv","source-events.csv","summary.json"})
      require(!std::filesystem::exists(out/name),"existing output refused");
  }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}
  std::vector<FeedbackRow> feedback;feedback.reserve(8192);
  std::vector<TxRow> tx;tx.reserve(32768);
  std::vector<PollRow> polls;polls.reserve(8192);
  std::vector<PollRow> events;events.reserve(8192);
  uint64_t last_event_count=0,next_sample=0;
  uint64_t feedback_gaps=0,tx_gaps=0,last_count=0,last_dispatch=0,start=0,maximum_work=0;
  std::string error;bool completed=false;
  rclcpp::init(0,nullptr);
  {
    auto options=rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false);
    auto node=std::make_shared<rclcpp::Node>("finite_passive_loading_event_reader",options);
    auto fs=node->create_subscription<Feedback>("/motor_3/feedback",rclcpp::QoS(4096).reliable(),[](Feedback::ConstSharedPtr){});
    auto ts=node->create_subscription<Completion>("/can/main/tx_completed",rclcpp::QoS(8192).reliable(),[](Completion::ConstSharedPtr){});
    Feedback f;Completion t;rclcpp::MessageInfo info;
    rclcpp::WaitSet wait_set;wait_set.add_subscription(fs);wait_set.add_subscription(ts);
    const auto boot=ns();unsigned lane=0;
    try {
      while(rclcpp::ok()) {
        auto now=ns();require(now-boot<14000000000ULL,"finite observer deadline");
        const auto begin=now;unsigned taken=0,empty=0;
        // A long individual take/preemption cannot be prevented by a budget;
        // actual iteration duration is retained and independently reviewed.
        while(taken<32 && ns()-begin<400000 && empty<2) {
          bool got=false;
          if(lane==0 && fs->take(f,info)) {
            got=true;const auto delivered=ns();
            require(f.motor_id==3 && f.absolute_position_valid && !f.target_active,"unexpected C feedback state");
            require(std::isfinite(f.receive_time)&&std::isfinite(f.native_position)&&std::isfinite(f.absolute_position)&&std::isfinite(f.velocity),"nonfinite C feedback");
            require(f.receive_time>0 && f.receive_time<=delivered*1e-9,"C feedback clock invalid");
            if(last_count && f.feedback_count!=last_count+1)++feedback_gaps;
            last_count=f.feedback_count;require(feedback.size()<8192,"feedback storage bound");
            feedback.push_back({delivered,f.feedback_count,f.receive_time,f.native_position,f.absolute_position,f.velocity});
          }else if(lane==1 && ts->take(t,info)) {
            got=true;const auto delivered=ns();const auto& fr=t.frame;
            require(t.epoch==epoch && t.send_completed_steady>0 && t.send_completed_steady<=delivered,"completion identity or clock invalid");
            require(fr.length==8 && fr.data.size()==8 && !fr.channel && !fr.extended && !fr.rtr && !fr.error && !fr.fd && !fr.brs,"unexpected frame shape");
            // This probe admits only disabled feedback queries or read-only
            // register queries. Any control frame terminates the passive run.
            require(fr.can_id==0x7ff && fr.data[0]>=1 && fr.data[0]<=3 && fr.data[1]==0,"non-query frame in passive run");
            const bool query=fr.data[2]==0xcc && fr.data[3]==0;
            const bool read=fr.data[2]==0x33;
            require((query||read)&&std::all_of(fr.data.begin()+4,fr.data.end(),[](auto v){return v==0;}),"non-readonly traffic in passive run");
            if(last_dispatch && t.dispatch_id!=last_dispatch+1)++tx_gaps;
            last_dispatch=t.dispatch_id;require(tx.size()<32768,"completion storage bound");
            std::array<uint8_t,8> data;std::copy(fr.data.begin(),fr.data.end(),data.begin());
            tx.push_back({delivered,t.send_completed_steady,t.dispatch_id,fr.can_id,data});
          }
          lane=1-lane;++taken;empty=got?0:empty+1;
        }
        now=ns();maximum_work=std::max(maximum_work,now-begin);
        if(!start) {
          if(now-boot>=1000000000 && !feedback.empty() && !tx.empty() &&
             now*1e-9-feedback.back().received<=.020 && now-tx.back().completed<=20000000) {
            start=now;next_sample=now;last_event_count=feedback.back().count;
          }
        }else {
          require(!feedback.empty()&&!tx.empty()&&polls.size()<8192,"source storage or availability invalid");
          const PollRow row{now,now-begin,feedback.back().count,tx.back().dispatch,
            now*1e-9-feedback.back().received,now-tx.back().completed,taken};
          if(feedback.back().count!=last_event_count) {
            require(events.size()<8192,"source event storage bound");
            events.push_back(row);last_event_count=feedback.back().count;
          }
          if(now>=next_sample) {
            polls.push_back(row);next_sample=start+((now-start)/2000000+1)*2000000;
          }
          if(now-start>=8000000000){completed=true;break;}
        }
        {auto ready=wait_set.wait(std::chrono::microseconds(200));(void)ready;}
      }
      if(!completed && error.empty())error="ROS shutdown before completion";
    }catch(const std::exception& e){error=e.what();}
  }
  rclcpp::shutdown();
  // Serialization occurs after acquisition. Online publish/log work is absent
  // here and must be included in a future active-producer timing qualification.
  std::ofstream f(out/"feedback.csv"),t(out/"tx.csv"),p(out/"source-samples.csv"),e(out/"source-events.csv"),s(out/"summary.json");
  f<<std::setprecision(17)<<"delivered_ns,count,received,native_position,absolute_position,velocity\n";
  for(const auto& r:feedback)f<<r.at<<','<<r.count<<','<<r.received<<','<<r.native<<','<<r.absolute<<','<<r.velocity<<'\n';
  t<<"delivered_ns,completed_ns,dispatch_id,can_id,frame\n";
  for(const auto& r:tx)t<<r.at<<','<<r.completed<<','<<r.dispatch<<','<<r.can_id<<','<<frame_hex(r.data)<<'\n';
  p<<std::setprecision(17)<<"now_ns,work_ns,feedback_count,dispatch_id,feedback_age,tx_age_ns,takes\n";
  std::vector<double> fa,ta,work,gap;size_t stale_f=0,stale_t=0;
  e<<std::setprecision(17)<<"now_ns,work_ns,feedback_count,dispatch_id,feedback_age,tx_age_ns,takes\n";
  std::vector<double> event_age,event_interval;
  for(size_t i=0;i<events.size();++i) {
    const auto& r=events[i];e<<r.at<<','<<r.work<<','<<r.feedback_count<<','<<r.dispatch<<','<<r.feedback_age<<','<<r.tx_age<<','<<r.takes<<'\n';
    event_age.push_back(r.feedback_age*1000);
    if(i)event_interval.push_back((r.at-events[i-1].at)*1e-6);
  }
  for(size_t i=0;i<polls.size();++i) {
    const auto& r=polls[i];p<<r.at<<','<<r.work<<','<<r.feedback_count<<','<<r.dispatch<<','<<r.feedback_age<<','<<r.tx_age<<','<<r.takes<<'\n';
    fa.push_back(r.feedback_age*1000);ta.push_back(r.tx_age*1e-6);work.push_back(r.work*1e-6);
    if(i)gap.push_back((r.at-polls[i-1].at)*1e-6);
    stale_f+=r.feedback_age>.020;stale_t+=r.tx_age>20000000;
  }
  s<<std::setprecision(17)<<"{\"completed\":"<<(completed?"true":"false")<<",\"error\":"<<json_quote(error)
   <<",\"feedback_rows\":"<<feedback.size()<<",\"tx_rows\":"<<tx.size()<<",\"source_polls\":"<<polls.size()
   <<",\"feedback_gaps\":"<<feedback_gaps<<",\"tx_gaps\":"<<tx_gaps<<",\"feedback_age_over20ms\":"<<stale_f
   <<",\"tx_age_over20ms\":"<<stale_t<<",\"maximum_poll_work_ms\":"<<maximum_work*1e-6<<",\"feedback_age_ms\":";
  write_quantiles(s,quantiles(fa));s<<",\"tx_age_ms\":";write_quantiles(s,quantiles(ta));
  s<<",\"poll_work_ms\":";write_quantiles(s,quantiles(work));s<<",\"poll_interval_ms\":";write_quantiles(s,quantiles(gap));
  s<<",\"source_events\":"<<events.size()<<",\"source_event_age_ms\":";write_quantiles(s,quantiles(event_age));
  s<<",\"source_event_interval_ms\":";write_quantiles(s,quantiles(event_interval));
  s<<",\"no_motor_commands\":true,\"hardware_admission\":false,\"active_workload_qualified\":false}\n";
  f.close();t.close();p.close();e.close();s.close();
  if(!f||!t||!p||!e||!s){std::cerr<<"output write failed\n";return 3;}
  std::cout<<"completed="<<completed<<" feedback="<<feedback.size()<<" tx="<<tx.size()<<" polls="<<polls.size()<<" error="<<error<<'\n';
  return completed?0:1;
}
