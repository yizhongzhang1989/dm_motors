#include "can_bus/router.hpp"
#include <iostream>
#include <iomanip>
#include <string>
using namespace can_bus;
Client make_client(const std::string& name,unsigned axis,bool mode4) {
  Client c;c.name=name;c.max_tx_hz=500;c.group=name=="B" ? "" : "pair";
  c.tx={{axis,0x7ff,false,0,{},{}},{axis+0x300,0x7ff,false,0,{},{}},
    {0x7ff,0x7ff,false,0,{static_cast<uint8_t>(axis),0},{255,255}}};
  Frame stop;stop.id=axis;stop.data.fill(255);stop.data[7]=0xfd;c.stops.push_back(stop);
  stop.id=axis+0x300;c.stops.push_back(stop);if(!mode4)c.stops.pop_back();return c;
}
void frame(const Frame& f) {
  std::cout<<f.id<<':'<<unsigned(f.length)<<':'<<unsigned(f.channel)<<':'<<f.fd<<f.brs<<f.extended<<f.rtr<<f.error<<':';
  for(unsigned i=0;i<f.length;++i)std::cout<<unsigned(f.data[i])<<',';
}
int main() {
  std::cout<<std::setprecision(17);
  for(unsigned scenario=0;scenario<16;++scenario) {
    Router r(100+scenario);const bool mode4=scenario&1;
    auto a=make_client("A",1,mode4),b=make_client("B",2,mode4);
    auto ta=r.add(a,0),tb=r.add(b,0);uint64_t seq[2]{},hb[2]{};uint32_t random=0x219030u+scenario;
    for(unsigned tick=0;tick<1000;++tick) {
      const double now=tick*.001;random^=random<<13;random^=random>>17;random^=random<<5;
      for(unsigned axis=0;axis<2;++axis) {
        auto& token=axis ? tb : ta;const auto& c=axis ? b : a;
        Frame neutral;neutral.id=axis+1;
        if(mode4)neutral=c.stops.back();
        try {
          if(tick%30==0)r.heartbeat(token,r.epoch,++hb[axis],tick%90==0,
            tick==900 && (scenario&2),now,static_cast<uint64_t>(now*1e9),neutral);
          Frame f;f.id=axis+1+(mode4 ? 0x300 : 0);f.data[0]=random&255;f.data[7]=(random>>8)&127;
          const unsigned op=(random>>(axis*4))&15;
          if(op==0){r.enqueue(token,r.epoch,++seq[axis],.1,1,c.stops.back(),now);}
          else if(op==1){f.id=0x7ff;f.data.fill(0);f.data[0]=axis+1;f.data[2]=0x33;f.data[3]=80;r.enqueue(token,r.epoch,++seq[axis],.01,3,f,now);}
          else if(op<13){r.enqueue(token,r.epoch,++seq[axis],(scenario&4) ? .002 : .02,0,f,now,true,static_cast<uint64_t>(now*1e9));}
        }catch(const std::exception& e){std::cout<<scenario<<','<<tick<<','<<axis<<",reject,"<<e.what()<<'\n';}
      }
      if(tick==450) {
        try {std::cout<<"maintenance,"<<r.maintenance(ta,r.epoch,true,.05,now)<<'\n';}
        catch(const std::exception& e){std::cout<<"maintenance-reject,"<<e.what()<<'\n';}
      }
      if(tick==700)r.withdraw();
      if(tick==720){ta=r.add(a,now);tb=r.add(b,now);seq[0]=seq[1]=hb[0]=hb[1]=0;}
      if(tick==990)r.shutdown();
      const bool ready=!(scenario&8) || tick%17>3;
#ifdef DISPATCH_CANDIDATE
      auto out=r.drain_dispatch(now,ready);
#else
      auto out=r.drain(now,ready);
#endif
      std::cout<<scenario<<','<<tick<<",drain,"<<out.size()<<',';
      for(const auto& item:out) {
#ifdef DISPATCH_CANDIDATE
        frame(item.frame);
#else
        frame(item);
#endif
        std::cout<<';';
      }
      std::cout<<"state,"<<r.queue_depth()<<','<<r.rejected<<','<<r.maintenance_owner;
      for(const auto& item:r.clients) {
        const auto& c=item.second;std::cout<<','<<item.first<<':'<<c.quiet<<c.revoked<<c.fault<<c.activity_requires_stop
          <<':'<<c.tx_sequence<<':'<<c.heartbeat_sequence<<':'<<c.next_tx<<':'<<c.stop_dispatched_steady<<':'<<c.pending.size();
      }
      std::cout<<'\n';
    }
  }
}
