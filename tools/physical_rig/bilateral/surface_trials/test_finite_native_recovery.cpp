#include "finite_native_recovery.hpp"
#include <cassert>
#include <iostream>
#include <vector>
using R=can_bus::FiniteNativeRecovery;
constexpr uint64_t start=1000000000;
void feedback(R &r,uint64_t now,bool a=true,bool c=true) {
  assert(r.observe(1,{now,2.,0.,0.,a?1u:0u},now));
  assert(r.observe(2,{now,-334.,0.,0.,0},now));
  assert(r.observe(3,{now,11.,0.,0.,c?1u:0u},now));
}
R armed() {R r;feedback(r,start);assert(r.arm(start));return r;}
void finish(R &r,unsigned actions,uint64_t now) {
  // STOP C precedes a renewed A hold; the terminal STOP A has no active frames.
  for(unsigned flag:{R::StopC,R::StopA,R::CBrake,R::ABrake,R::Poll})
    if(actions&flag) assert(r.completed(flag,now));
}
int main() {
  unsigned tests=0;
  {
    R r;assert(!r.request(start,"unarmed"));assert(r.actions(start)==0);
    feedback(r,start,false,false);assert(!r.arm(start));++tests;
  }
  {
    auto r=armed();assert(r.request(start,"test"));
    assert(!r.request(start+1000,"repeat"));assert(!r.arm(start+1000));
    const auto original=r.requested_at();
    unsigned cbrakes=0,aholds=0;uint64_t last_cbrake=0;
    for(uint64_t now=start;now<start+8000000000 && !r.terminal();now+=1000000) {
      if(now>start)feedback(r,now,!r.a_stop_at(),!r.c_stop_at());
      unsigned a=r.actions(now);assert(!(a&R::StopAll));
      if(a&R::CBrake){++cbrakes;last_cbrake=now;assert(!r.c_stop_at());}
      if(a&R::ABrake){++aholds;assert(!r.a_stop_at());}
      if(a&R::StopC && !r.c_stop_at())assert(now-r.c_brake_at()>=R::brake_duration);
      if(a&R::StopA)assert(now-r.c_stop_at()>=R::a_hold_duration);
      if(a)finish(r,a,now+100000); // nonzero host transmission time
      assert(!r.request(now+100000,"cannot extend recovery"));
    }
    assert(r.phase()==R::Phase::Done && r.requested_at()==original);
    assert(cbrakes==151 && aholds>=2650 && last_cbrake<r.c_stop_at());++tests;
  }
  {
    auto r=armed();auto a=r.actions(start+R::freshness);
    assert(a&R::CBrake);assert(r.recovering());++tests;
  }
  {
    auto r=armed();r.request(start,"lost completion");assert(r.actions(start)&R::CBrake);
    assert(r.actions(start+R::send_deadline)==R::StopAll);++tests;
  }
  {
    auto r=armed();r.request(start,"late completion");auto a=r.actions(start);assert(a&R::CBrake);
    assert(!r.completed(R::CBrake,start+R::send_deadline));assert(r.phase()==R::Phase::HardStop);++tests;
  }
  {
    auto r=armed();r.request(start,"clock test");assert(r.actions(start-1)==R::StopAll);++tests;
  }
  {
    auto r=armed();assert(r.observe(1,{start+1,2.02,0.,0.,1},start+1));
    assert(r.actions(start+1)==R::StopAll);++tests;
  }
  {
    auto r=armed();r.request(start,"test");auto a=r.actions(start);finish(r,a,start);
    r.hard_stop("operator");assert(r.actions(start+1)==R::StopAll);
    assert(!r.request(start+2,"restart"));++tests;
  }
  {
    auto r=armed();r.request(start,"lost native stream");auto a=r.actions(start);finish(r,a,start);
    assert(r.actions(start+R::recovery_feedback_timeout)==R::StopAll);++tests;
  }
  for(unsigned axis:{1u,3u}) {
    auto r=armed();r.request(start,"unexpected disable");auto a=r.actions(start);finish(r,a,start);
    assert(r.observe(axis,{start+1,axis==1?2.:11.,0.,0.,0},start+1));
    assert(r.actions(start+1)==R::StopAll);++tests;
  }
  {
    auto r=armed();r.request(start,"disable acknowledgement missing");
    for(uint64_t now=start;now<start+8000000000 && !r.terminal();now+=1000000) {
      if(now>start)feedback(r,now,true,!r.c_stop_at()); // A never reports disabled
      unsigned a=r.actions(now);if(a && !(a&R::StopAll))finish(r,a,now);
    }
    assert(r.phase()==R::Phase::HardStop && r.a_stop_at());++tests;
  }
  {
    auto r=armed();assert(!r.normal_finish(start));
    for(uint64_t t=start;t<=start+300000000;t+=2000000) {
      if(t>start)feedback(r,t);
      r.normal_c_completed(true,t);
      if(t<start+300000000)assert(!r.normal_finish(t));
    }
    assert(r.normal_finish(start+300000000));
    assert(!r.normal_finish(start+300000001));
    auto a=r.actions(start+300000001);
    assert((a&R::StopC) && !(a&R::CBrake));finish(r,a,start+300000002);
    assert(r.c_brake_at()==start && r.c_stop_at()-r.c_brake_at()==300000002);
    for(uint64_t t=start+302000000;t<start+8000000000 && !r.terminal();t+=1000000) {
      feedback(r,t,!r.a_stop_at(),false);a=r.actions(t);assert(!(a&R::CBrake));
      if(a)finish(r,a,t);
    }
    assert(r.phase()==R::Phase::Done);++tests;
  }
  for(unsigned broken:{0u,1u,2u}) {
    auto r=armed();
    for(uint64_t t=start;t<=start+300000000;t+=2000000) {
      if(t>start)feedback(r,t);
      if(broken==0 && t==start+150000000)r.normal_c_completed(false,t);
      else if(broken!=1 || t!=start+150000000)r.normal_c_completed(true,t);
    }
    if(broken==2) {feedback(r,start+304000000);assert(!r.normal_finish(start+304000000));}
    else assert(!r.normal_finish(start+300000001));
    assert(r.phase()==R::Phase::Armed);++tests;
  }
  {
    auto r=armed();r.normal_c_completed(true,start);r.hard_stop("explicit stop");
    assert(!r.normal_finish(start+300000000));++tests;
  }
  std::cout<<tests<<" finite native recovery scenarios passed\n";
}
