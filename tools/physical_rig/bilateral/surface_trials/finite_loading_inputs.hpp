#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

namespace surface_research {
// Causal input boundary for the finite native-P amplitude experiment. A send
// completion proves a host send returned, not device application. Each effort
// estimate uses that frame's OWN preparation snapshot, never a later feedback.
class FiniteLoadingSnapshotCache {
 public:
  static constexpr uint64_t max_age_ns=20000000, warmup_ns=250000000;
  struct Binding { uint64_t epoch{}; std::string a_source,c_source,a_token,c_token; };
  struct Context {
    bool present{},held{},absolute_position_valid{};
    std::string source_id,session_id,publisher_id;
    uint64_t lifecycle{},source_sequence{},accepted_steady{},valid_until_steady{};
    int64_t source_stamp_ns{};
    unsigned motor_id{};
    double mapping_p{},mapping_v{},mapping_t{},position{},velocity{},kp{},kd{},feedforward{};
    uint64_t feedback_received_steady{},feedback_count{},prepared_steady{};
    double feedback_position{},feedback_absolute_position{},feedback_velocity{};
  };
  struct Event {
    uint64_t delivery{},epoch{},dispatch{},submitted{},selected{},send_started{},completed{};
    std::string token,client_name;
    unsigned origin{},can_id{},channel{},length{};
    bool active{},extended{},rtr{},error{},fd{},brs{};
    std::array<uint8_t,8> bytes{};
    Context context;
  };
  struct NativeTarget { double position,velocity,kp,kd,torque; };
  struct Snapshot { Event event; double full_input{}; };
  struct Pair { Snapshot a,c; uint64_t now{},latest_dispatch{},latest_delivery{}; };

  explicit FiniteLoadingSnapshotCache(Binding binding):binding_(std::move(binding)) {
    if(!binding_.epoch || binding_.a_source.empty() || binding_.c_source.empty() ||
       binding_.a_source==binding_.c_source || binding_.a_token.empty() ||
       binding_.c_token.empty() || binding_.a_token==binding_.c_token)
      fail("binding");
  }
  static NativeTarget decode(const std::array<uint8_t,8>& b) {
    return {((unsigned(b[0])<<8)|b[1])*25./65535.-12.5,
      ((unsigned(b[2])<<4)|(b[3]>>4))*100./4095.-50.,
      (((unsigned(b[3])&15)<<8)|b[4])*500./4095.,
      ((unsigned(b[5])<<4)|(b[6]>>4))*5./4095.,
      (((unsigned(b[6])&15)<<8)|b[7])*20./4095.-10.};
  }
  static double effort(const NativeTarget& t,double native_q,double velocity) {
    return t.kp*(t.position-native_q)+t.kd*(t.velocity-velocity)+t.torque;
  }
  // Use the actual callback/take completion clock, never a ROS/header clock or
  // the embedded send time. Before ARM only, a gap restarts the warmup window.
  void observe(const Event& e,uint64_t own_published_sequence) {
    try { ensure(); observe_checked(e,own_published_sequence); }
    catch(...) { failed_=true; throw; }
  }
  bool ready(uint64_t now) const {
    return !failed_ && seen_ && now>=delivery_ && now-delivery_<=max_age_ns &&
      now-completed_<=max_age_ns &&
      now>=continuous_since_ && now-continuous_since_>=warmup_ns;
  }
  void arm(uint64_t now) {
    ensure();
    if(armed_ || !ready(now)) poison("arm_without_continuous_fresh_stream");
    armed_=true;
  }
  Pair pair(uint64_t now) {
    try {
      ensure();
      if(!armed_ || !ready(now) || !have_[0] || !have_[1]) fail("missing_pair");
      for(const auto& s:latest_) {
        const auto& e=s.event; const auto& c=e.context;
        if(now<e.delivery || now<c.feedback_received_steady ||
           now-c.feedback_received_steady>max_age_ns || now-e.completed>max_age_ns ||
           c.valid_until_steady<now)
          fail("stale_pair");
        if(!std::isfinite(s.full_input) || std::abs(s.full_input)>.8)
          fail("snapshot_effort");
      }
      return {latest_[0],latest_[1],now,dispatch_,delivery_};
    } catch(...) { failed_=true; throw; }
  }
  void start(uint64_t now) {
    if(started_) poison("duplicate_start");
    (void)pair(now);started_=true;
  }
  bool failed()const{return failed_;}
  uint64_t warmup_gaps()const{return warmup_gaps_;}
  uint64_t latest_dispatch()const{return dispatch_;}

  // The ROS adapter deliberately has no executor, clock, or motor operations.
  // A template keeps this boundary independently testable without middleware.
  template<class Tx> static Event from_message(const Tx& v,uint64_t delivery) {
    Event e;e.delivery=delivery;e.epoch=v.epoch;e.dispatch=v.dispatch_id;
    e.submitted=v.submitted_steady;e.selected=v.selected_steady;
    e.send_started=v.send_started_steady;e.completed=v.send_completed_steady;
    e.token=v.token;e.client_name=v.client_name;e.origin=v.origin;e.active=v.active;
    e.can_id=v.frame.can_id;e.channel=v.frame.channel;e.length=v.frame.length;
    e.extended=v.frame.extended;e.rtr=v.frame.rtr;e.error=v.frame.error;
    e.fd=v.frame.fd;e.brs=v.frame.brs;
    for(size_t i=0;i<e.bytes.size();++i)e.bytes[i]=v.frame.data[i];
    const auto& c=v.context;
    e.context={c.present,c.held,c.absolute_position_valid,c.source_id,c.session_id,c.publisher_id,
      c.lifecycle,c.source_sequence,c.accepted_steady,c.valid_until_steady,c.source_stamp_ns,
      c.motor_id,c.mapping_p,c.mapping_v,c.mapping_t,c.position,c.velocity,c.kp,c.kd,c.feedforward,
      c.feedback_received_steady,c.feedback_count,c.prepared_steady,c.feedback_position,
      c.feedback_absolute_position,c.feedback_velocity};
    return e;
  }
 private:
  [[noreturn]] static void fail(const char* reason) {
    throw std::runtime_error(std::string("loading_input_")+reason);
  }
  [[noreturn]] void poison(const char* reason){failed_=true;fail(reason);}
  void ensure()const{if(failed_)fail("latched_fault");}
  static bool finite(const Context& c) {
    for(double x:{c.mapping_p,c.mapping_v,c.mapping_t,c.position,c.velocity,c.kp,c.kd,
        c.feedforward,c.feedback_position,c.feedback_absolute_position,c.feedback_velocity})
      if(!std::isfinite(x))return false;
    return true;
  }
  void observe_checked(const Event& e,uint64_t own_sequence) {
    if(e.epoch!=binding_.epoch || !e.dispatch || !e.delivery ||
       !e.selected || e.selected>e.send_started || e.send_started>e.completed ||
       e.completed>e.delivery)fail("global_identity_or_clock");
    if(seen_ && (e.delivery<delivery_ || e.completed<completed_ || e.dispatch<=dispatch_))
      fail("global_order");
    if(seen_ && (e.dispatch!=dispatch_+1 || e.delivery-delivery_>max_age_ns)) {
      if(armed_)fail("dispatch_gap");
      ++warmup_gaps_;continuous_since_=e.delivery;have_={false,false};
    }
    if(!seen_)continuous_since_=e.delivery;
    seen_=true;delivery_=e.delivery;completed_=e.completed;dispatch_=e.dispatch;
    const auto& c=e.context;
    const bool frame_axis=e.can_id==1 || e.can_id==3;
    const bool context_axis=c.present && (c.motor_id==1 || c.motor_id==3);
    if(!frame_axis && !context_axis) {
      // A/C read-only parameter queries are allowed during motion. Disabled
      // feedback queries, broadcast commands and enable/disable are not.
      if(started_ && e.can_id==0x7ff && (e.bytes[0]==1 || e.bytes[0]==3)) {
        if(e.length!=8 || e.extended || e.rtr || e.error || e.fd || e.brs ||
           e.bytes[1]!=0 || e.bytes[2]!=0x33 || e.bytes[4]!=0 || e.bytes[5]!=0 ||
           e.bytes[6]!=0 || e.bytes[7]!=0 || e.origin!=0)
          fail("unexpected_axis_broadcast");
      }
      return;
    }
    if(!c.present) { if(started_)fail("axis_without_context");return; }
    const unsigned id=c.motor_id;const size_t k=id==1?0:1;
    const std::string& source=k==0?binding_.a_source:binding_.c_source;
    if(c.source_id!=source) { if(armed_)fail("source_changed");return; }
    if(!context_axis || e.can_id!=id || e.channel!=0 || e.length!=8 || e.extended || e.rtr || e.error ||
       e.fd || e.brs || e.origin!=0 || !e.active ||
       e.token!=(k==0?binding_.a_token:binding_.c_token) ||
       e.client_name!="/motor_"+std::to_string(id)+"/motor_controller" ||
       c.held || !c.session_id.empty() || c.publisher_id.empty() || !c.lifecycle ||
       !c.source_sequence || (id==3 && c.source_sequence>own_sequence) ||
       c.source_stamp_ns<=0 || !c.feedback_count || !c.absolute_position_valid ||
       !finite(c) || c.mapping_p!=12.5 || c.mapping_v!=50. || c.mapping_t!=10.)
      fail("axis_identity_or_sample");
    if(!c.accepted_steady || !c.feedback_received_steady ||
       c.accepted_steady>c.prepared_steady || c.feedback_received_steady>c.prepared_steady ||
       c.prepared_steady>e.submitted || e.submitted>e.selected ||
       c.valid_until_steady<e.completed)fail("axis_clock");
    if(have_[k]) {
      const auto& p=latest_[k].event.context;
      if(c.publisher_id!=p.publisher_id || c.lifecycle!=p.lifecycle ||
         c.source_sequence<p.source_sequence || c.source_stamp_ns<p.source_stamp_ns ||
         c.accepted_steady<p.accepted_steady || c.prepared_steady<p.prepared_steady ||
         c.feedback_count<p.feedback_count || c.feedback_received_steady<p.feedback_received_steady)
        fail("axis_order_or_owner");
      if((c.feedback_count==p.feedback_count || c.feedback_received_steady==p.feedback_received_steady) &&
         (c.feedback_count!=p.feedback_count || c.feedback_received_steady!=p.feedback_received_steady ||
          c.feedback_position!=p.feedback_position ||
          c.feedback_absolute_position!=p.feedback_absolute_position || c.feedback_velocity!=p.feedback_velocity))
        fail("changed_feedback_snapshot");
      if(c.source_sequence==p.source_sequence &&
         (c.source_stamp_ns!=p.source_stamp_ns || c.accepted_steady!=p.accepted_steady ||
          c.valid_until_steady!=p.valid_until_steady || c.position!=p.position ||
          c.velocity!=p.velocity || c.kp!=p.kp || c.kd!=p.kd || c.feedforward!=p.feedforward))
        fail("changed_source_request");
    }
    latest_[k]={e,effort(decode(e.bytes),c.feedback_position,c.feedback_velocity)};have_[k]=true;
  }
  Binding binding_;
  std::array<Snapshot,2> latest_{};
  std::array<bool,2> have_{};
  uint64_t dispatch_{},delivery_{},completed_{},continuous_since_{},warmup_gaps_{};
  bool seen_{},armed_{},started_{},failed_{};
};
} // namespace surface_research
