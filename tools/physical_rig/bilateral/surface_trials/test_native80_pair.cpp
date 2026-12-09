#include "native80_pair.hpp"
#include <cassert>
#include <iostream>
#include <limits>
using namespace surface_research;
constexpr std::int64_t ms=1'000'000;
std::array<Native80Binding,2> bindings{{{1,"offline-A",17,9,1},{2,"offline-B",17,9,1}}};
Native80Request request(unsigned a,unsigned seq,std::int64_t t) {
  return {bindings[a],seq,t,t,{0x7ff,{std::uint8_t(a+1),0,0x33,80,0,0,0,0},8}};
}
Native80Observation observation(Native80Request r,float q,std::int64_t rx) {
  Native80Observation o;o.request=r;o.reply=r.wire;o.reply.can_id=0;
  o.rx_ns=rx;o.completed_ns=rx+ms;o.position=q;std::memcpy(&o.raw_value,&q,4);
  for(unsigned i=0;i<4;++i)o.reply.data[4+i]=(o.raw_value>>(i*8))&255;
  return o;
}
template<class F> void reject(F fn) {bool yes=false;try{fn();}catch(const std::invalid_argument&){yes=true;}assert(yes);}
void add(Native80Pairs& p,unsigned a,unsigned seq,std::int64_t t,float q) {
  auto r=request(a,seq,t);p.request(r,t);auto o=observation(r,q,t+2*ms);p.accept(o,o.completed_ns);
}
int main() {
  Native80Pairs p(bindings);assert(!p.pair(0));
  add(p,0,1,0,5);add(p,1,1,ms,-334);assert(!p.pair(4*ms));
  add(p,0,2,8*ms,5.008f);
  auto paired=p.pair(11*ms);assert(paired && paired->common_ns==3*ms);
  assert(paired->position[0]==5.+(double(5.008f)-5.)/8. && paired->position[1]==-334.);
  assert(paired->lower_sequence[0]==1 && paired->upper_sequence[0]==2);
  assert(paired->lower_ns[0]==2*ms && paired->upper_ns[0]==10*ms);
  auto origin=p.bind_origin(11*ms);reject([&]{p.bind_origin(11*ms);});
  reject([&]{p.pair(10*ms);});reject([&]{p.pair(24*ms);});
  assert(p.origin()->position==origin.position);
  // Every invalid receive is followed by the exact valid receive into the same
  // pending request, proving rejection does not consume that request or counter.
  for(unsigned fault=0;fault<17;++fault) {
    Native80Pairs q(bindings);auto r=request(0,1,0);q.request(r,0);
    auto good=observation(r,5.1f,2*ms),bad=good;
    switch(fault) {
      case 0:bad.request.binding.source="other";break;
      case 1:++bad.request.binding.epoch;break;
      case 2:++bad.request.binding.bus_epoch;break;
      case 3:++bad.request.binding.lifecycle;break;
      case 4:bad.request.binding.axis=2;break;
      case 5:++bad.request.sequence;break;
      case 6:++bad.request.tx_ns;break;
      case 7:bad.request.wire.data[3]=81;break;
      case 8:bad.reply.can_id=1;break;
      case 9:bad.reply.data[3]=81;break;
      case 10:bad.reply.data[0]=2;break;
      case 11:++bad.raw_value;break;
      case 12:bad.position+=.001;break;
      case 13:bad.rx_ns=-1;break;
      case 14:bad.completed_ns=4*ms;break;
      case 15:bad.reply.length=7;break;
      case 16:bad=observation(r,std::numeric_limits<float>::quiet_NaN(),2*ms);break;
    }
    reject([&]{q.accept(bad,3*ms);});q.accept(good,3*ms);
    reject([&]{q.accept(good,3*ms);});
    auto next=request(0,2,8*ms);q.request(next,8*ms);
    reject([&]{q.request(next,8*ms);});
    auto second=observation(next,5.2f,10*ms);
    reject([&]{q.accept(second,30*ms);});q.accept(second,11*ms);
  }
  for(unsigned fault=0;fault<7;++fault) {
    Native80Pairs q(bindings);auto good=request(0,1,0),bad=good;
    switch(fault) {
      case 0:bad.sequence=2;break;case 1:bad.tx_ns=ms;break;
      case 2:bad.requested_ns=-1;break;case 3:bad.wire.data[3]=81;break;
      case 4:bad.wire.data[4]=1;break;case 5:bad.wire.can_id=1;break;
      case 6:bad.binding.source="foreign";break;
    }
    reject([&]{q.request(bad,0);});q.request(good,0);
    q.accept(observation(good,5,2*ms),3*ms);
  }
  // Equal RX clocks and >20ms gaps reject without advancing history.
  Native80Pairs gap(bindings);add(gap,0,1,0,5);
  auto r=request(0,2,22*ms);gap.request(r,22*ms);
  auto g=observation(r,5,24*ms);reject([&]{gap.accept(g,25*ms);});
  p.retire();assert(p.retired() && !p.origin());
  reject([&]{p.pair(11*ms);});reject([&]{p.request(request(1,2,12*ms),12*ms);});
  Native80Pairs renewed(bindings);assert(!renewed.origin() && !renewed.pair(0));
  std::cout<<"RID80 provenance, raw float, causal brackets, own origin, atomic rejection and retirement passed\n";
}
