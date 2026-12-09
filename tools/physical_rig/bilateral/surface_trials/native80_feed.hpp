#pragma once
#include "native80_pair.hpp"
#include <dm_motor_control/simulation/device.hpp>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace surface_research {
// Conditional OFFLINE sensor/transport hypothesis. Source binding is synthetic;
// it grants no access to the live A/C RID81 or B RID80 subscriptions.
class Native80Feed {
 public:
  Native80Feed(const std::string& path,bool stress):pairs(bindings()),stress_(stress),log_(path) {
    if(!log_)throw std::runtime_error("Cannot write native80 wire evidence");
    log_<<std::setprecision(17)<<"axis,sequence,source,epoch,bus_epoch,lifecycle,request_tick,device_tick,rx_tick,completed_tick,request_hex,device_reply_hex,reply_hex,position,retired\n";
  }
  void poll(std::int64_t tick,std::array<dm_motor::simulation::VirtualMotor,3>& motors) {
    constexpr std::int64_t ticks_per_ms=32;
    const auto ns=tick*31250;
    for(std::size_t a=0;a<2;++a) {
      auto& slot=pending_[a];
      if(slot && tick==slot->device_tick) {
        dm_motor::Frame f;f.id=slot->observation.request.wire.can_id;f.length=8;
        f.data=slot->observation.request.wire.data;
        const auto replies=motors[a].receive(f,tick*(1./32000));
        if(replies.size()!=1)throw std::runtime_error("Missing offline RID80 reply");
        slot->device_reply={replies[0].id,replies[0].data,replies[0].length};
        auto& o=slot->observation;o.reply=slot->device_reply;
        std::uint32_t raw=0;for(unsigned i=0;i<4;++i)raw|=std::uint32_t(o.reply.data[4+i])<<(i*8);
        float sample;std::memcpy(&sample,&raw,4);
        double value=sample;
        // A's observed level spacing is about38.147urad, far above its float ULP.
        // B is encoded at its actual -334rad coordinate, preserving float32 ULP.
        // Fixed stress adds a .2mrad peak-to-peak deterministic sensor variation;
        // this is not an identified noise model or an accuracy bound.
        if(stress_)value+=.0001*std::sin(2*std::acos(-1.)*(double(o.request.sequence%31)/31.+a*.5));
        if(a==0)value=std::round(value/0.00003814697265625)*0.00003814697265625;
        sample=static_cast<float>(value);o.position=sample;std::memcpy(&o.raw_value,&sample,4);
        for(unsigned i=0;i<4;++i)o.reply.data[4+i]=(o.raw_value>>(i*8))&255;
      }
      if(slot && ns==slot->observation.completed_ns) {
        const auto& o=slot->observation;
        if(!pairs.retired())pairs.accept(o,ns);
        const auto& r=o.request;const auto& b=r.binding;
        log_<<a+1<<','<<r.sequence<<','<<b.source<<','<<b.epoch<<','<<b.bus_epoch<<','<<b.lifecycle<<','
          <<r.tx_ns/31250<<','<<slot->device_tick<<','<<o.rx_ns/31250<<','<<tick<<','
          <<hex(r.wire)<<','<<hex(slot->device_reply)<<','<<hex(o.reply)<<','<<o.position<<','<<pairs.retired()<<'\n';
        if(!log_)throw std::runtime_error("Native80 wire log failed");
        slot.reset();
      }
      const auto phase=std::int64_t(a)*ticks_per_ms;
      if(!pairs.retired() && !slot && tick>=phase && (tick-phase)%(8*ticks_per_ms)==0) {
        auto r=Native80Request{bindings()[a],++sequences_[a],ns,ns,
          {0x7ff,{std::uint8_t(a+1),0,0x33,80,0,0,0,0},8}};
        pairs.request(r,ns);
        Native80Observation o;o.request=r;
        const auto reply_delay=stress_ && r.sequence%4==2 ? 5 : 1;
        o.rx_ns=ns+(1+reply_delay)*1'000'000;
        o.completed_ns=o.rx_ns+(stress_ ? 4'000'000 : 0);
        slot=Pending{o,tick+ticks_per_ms,{}};
      }
    }
  }
  void retire() {pairs.retire();}
  Native80Pairs pairs;
 private:
  struct Pending {Native80Observation observation;std::int64_t device_tick;Native80Wire device_reply;};
  static std::array<Native80Binding,2> bindings() {
    return {{{1,"offline261-A-rid80",261,1,1},{2,"offline261-B-rid80",261,1,1}}};
  }
  static std::string hex(const Native80Wire& f) {
    std::ostringstream s;s<<std::hex<<std::setfill('0');
    for(auto byte:f.data)s<<std::setw(2)<<unsigned(byte);
    return s.str();
  }
  bool stress_;
  std::ofstream log_;
  std::array<std::optional<Pending>,2> pending_;
  std::array<std::uint64_t,2> sequences_{};
};
} // namespace surface_research
