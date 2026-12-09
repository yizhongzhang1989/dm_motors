#pragma once
#include "can_bus/ff_send_boundary.hpp"
#include "dm_motor_control/core.hpp"
#include "dm_motor_bilateral_control/bilateral.hpp"
#include <fstream>
#include <iomanip>
namespace surface_research {
// Offline host-send abstraction: exact current broker residual algorithm;
// zero send duration, explicit integer physics clock, no ROS/broker scheduling.
// This does not identify hardware delays or qualify physical impulse/passivity.
class KnownFreeSendModel {
 public:
  explicit KnownFreeSendModel(const std::string& path,bool enabled,bool identities=false):enabled_(enabled),boundary_(42,1),trace_(path){
    if(!trace_)throw std::runtime_error("Residual model trace unavailable");
    trace_<<std::setprecision(17)<<"tick,source_tick,mode,lower,selected,requested,decoded,residual,discarded,full_native,hold_ns,fault\n";
    if(identities) {
      identities_.open(path+".sources.csv");
      if(!identities_)throw std::runtime_error("Residual identity trace unavailable");
      identities_<<"tick,source_id,publisher_id,source_reset,mode\n";
    }
  }
  dm_motor::Frame apply(dm_motor::Frame f,const dm_motor::Command& q,
      const dm_motor_bilateral_control::Sample& feedback,double native_position,
      int64_t tick,int64_t source_tick,bool active,
      const char* source_id="model-A",const char* publisher_id="model-publisher-A"){
    if(!enabled_)return f;
    auto d=dispatch(f,tick);d.active=active && feedback.sequence>0 && source_tick>0;
    if(d.active){
      auto& c=d.context;
      const auto accepted=clock(source_tick),now=clock(tick);
      c.origin={true,false,source_id,"model-session",1,uint64_t(source_tick)+1,
        accepted,accepted+100000000,int64_t(accepted),publisher_id};
      c.motor_id=1;c.mapping_p=12.5;c.mapping_v=50.;c.mapping_t=10.;
      c.position=q.p;c.velocity=q.v;c.kp=q.kp;c.kd=q.kd;c.feedforward=q.t;
      c.feedback_received_steady=1000000000ull+uint64_t(std::llround(feedback.time*1e9));
      c.feedback_count=feedback.sequence;c.prepared_steady=now;
      c.feedback_position=native_position;c.feedback_absolute_position=feedback.position;
      c.feedback_velocity=feedback.velocity;c.absolute_position_valid=true;
    }
    return transmit(d,f,tick,source_tick);
  }
  void withdraw(int64_t tick){
    if(!enabled_)return;
    dm_motor::Frame f;f.id=1;f.data.fill(255);f.data[7]=0xfd;
    auto d=dispatch(f,tick);d.priority=1;d.active=false;
    (void)transmit(d,f,tick,tick);
    if(boundary_.active())throw std::runtime_error("Residual survives STOP");
  }
 private:
  static uint64_t clock(int64_t tick){
    if(tick<0)throw std::invalid_argument("Negative model clock");
    return 1000000000ull+uint64_t(tick)*31250ull;
  }
  can_bus::Dispatch dispatch(const dm_motor::Frame& f,int64_t tick){
    can_bus::Dispatch d;d.epoch=42;d.dispatch_id=++sequence_;d.sequence=sequence_;
    d.token="model-driver";d.client_name="model-driver";d.selected_steady=d.sent_steady=clock(tick);
    d.expires_steady=clock(tick)+100000000;d.frame.id=f.id;
    std::copy(f.data.begin(),f.data.end(),d.frame.data.begin());return d;
  }
  dm_motor::Frame transmit(const can_bus::Dispatch& d,dm_motor::Frame f,int64_t tick,int64_t source_tick){
    auto result=boundary_.transmit(d,[](const can_bus::Frame&){},[&]{return clock(tick);});
    const auto& w=result.residual;
    if(identities_.is_open())identities_<<tick<<','<<d.context.origin.source_id<<','<<d.context.origin.publisher_id<<','<<w.source_reset<<','<<unsigned(w.mode)<<'\n';
    trace_<<tick<<','<<source_tick<<','<<unsigned(w.mode)<<','<<w.lower_code<<','<<w.selected_code<<','
      <<w.requested<<','<<w.decoded<<','<<w.residual<<','<<w.discarded<<','<<w.full_native<<','<<w.hold_ns<<','<<unsigned(w.fault)<<'\n';
    if(!trace_ || w.fault)throw std::runtime_error("Residual model send completion fault");
    std::copy_n(result.completion.dispatch.frame.data.begin(),8,f.data.begin());return f;
  }
  bool enabled_;can_bus::FfSendBoundary boundary_;std::ofstream trace_,identities_;uint64_t sequence_{};
};
}
