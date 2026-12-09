#include "b_contract.hpp"
#include "governor.hpp"
#include "b_raw_feedback.hpp"
#include <cassert>
#include <vector>
#include <iostream>
struct Frame {int can_id=0,channel=0,length=8;bool extended=false,rtr=false,error=false,fd=false,brs=false;uint64_t received_steady=100;std::vector<unsigned char> data{0x12,0x80,0,0x80,0,0,20,20};};
template<class F> void rejects(F f){bool caught=false;try{f();}catch(...){caught=true;}assert(caught);}
int main(){
  b_positioning::entry(-330.0442,-5.0391);
  rejects([]{b_positioning::entry(-334.5,-9.5);});
  for(double v:{-.5,-.04,0.,.5}) {
    b_positioning::Governor g;double previous=g.accumulator;
    for(int i=0;i<15000;++i){auto t=g.tick(v);b_positioning::target(t);assert(std::abs(g.accumulator-previous)<=.000020000001);previous=g.accumulator;}
    rejects([&]{g.tick(v);});
  }
  b_positioning::Governor g;rejects([&]{g.tick(NAN);});
  auto bad=b_positioning::initial();bad.kp=.1;rejects([&]{b_positioning::target(bad);});
  bad=b_positioning::initial();bad.torque=-.4;rejects([&]{b_positioning::target(bad);});
  assert(!b_positioning::sample(1.,.99,-5.,0.,.1,1,-5.,true));
  assert(b_positioning::sample(1.,.99,-5.14,-.2,-.1,1,-5.,true));
  rejects([]{b_positioning::sample(1.,.97,-5.,0.,.1,1,-5.,true);});
  rejects([]{b_positioning::sample(1.,.99,-5.321,0.,.1,1,-5.,true);});
  rejects([]{b_positioning::sample(1.,.99,-5.,.501,.1,1,-5.,true);});
  rejects([]{b_positioning::sample(1.,.99,-5.,0.,.801,1,-5.,true);});
  Frame f;assert(surface_research::static_raw_feedback(f)->status==1);
  f.data[0]=0x13;rejects([&]{surface_research::static_raw_feedback(f);});
  f.data={2,0,0x33,81,0,0,0,0};assert(!surface_research::static_raw_feedback(f));
  std::cout<<"full60000governortickencoded-domain; wrongP/effort/age/travel/speed/axis and maintenance exclusions passed\n";
}
