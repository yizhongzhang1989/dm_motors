#include "c_onset_probe.hpp"
#include <cassert>
#include <iostream>
#include <limits>
using namespace c_onset_probe;
template<class F> void rejected(F fn) {
  bool caught=false;try { fn(); } catch(const std::invalid_argument&) { caught=true; }assert(caught);
}
double raw(int direction,double speed) { return direction*speed-50./4095.; }
int main() {
  int scenarios=0;
  for(int direction:{-1,1}) for(int kind=0;kind<6;++kind) {
    Policy policy(0.,0.,direction,Historical491128,OpposedAJointMotion);
    int brake=-1;
    for(int tick=0;tick<=maximum_ticks;++tick) {
      const double now=tick*step;
      const bool moving=now>=.2;
      const bool compact=moving && (kind==0 || kind==2 || kind==4 || (kind==3 && tick%50<30));
      policy.observe(now,tick+1,0.,raw(-direction,compact ? velocity_bin : 0.));
      if(tick%4==0) {
        const double q=(kind==2 ? 0. : (kind==5 ? direction : -direction)*.04*std::max(0.,now-.2));
        policy.observe_output(now,tick+1,q);
      }
      if(kind==4 && tick==120)policy.brake_for_travel_reserve();
      const auto target=policy.at_observed(tick,now);
      if(target.phase==Brake && brake<0)brake=tick;
      if(target.phase==Done) { assert(tick==brake+252);break; }
    }
    assert(policy.reason()==(kind==0 ? OutputMotionOnset : kind==4 ? TravelReserve : kind==5 ? OppositeMotion : NoOnset));
    if(kind==0)assert(brake*step>=.290-1e-12 && brake*step<=.34);
    ++scenarios;
  }
  // No repeated poll can manufacture either positive duration or occupancy.
  CompactMotion one(0.,1);one.observe(.3,1,0.,raw(1,velocity_bin));
  for(int i=0;i<100;++i)one.observe(.3,1,0.,raw(1,velocity_bin));
  assert(!one.evidence(.319).supported);
  rejected([&]{one.observe(.3,1,1.,raw(1,velocity_bin));});
  rejected([&]{one.observe(.299,2,0.,raw(1,velocity_bin));});
  rejected([&]{one.observe(.301,0,0.,raw(1,velocity_bin));});
  rejected([&]{one.observe(.301,2,0.,std::numeric_limits<double>::quiet_NaN());});
  assert(one.evidence(.3).positive_samples==1);
  rejected([&]{one.evidence(.299);});
  for(int i=1;i<=60;++i)one.observe(.3+i*.002,i+1,0.,raw(1,velocity_bin));
  assert(one.evidence(.42).supported);
  assert(!one.evidence(.440000001).supported);
  one.observe(.442,62,0.,raw(1,velocity_bin));assert(!one.evidence(.442).supported);
  one.observe(.444,63,0.,raw(1,0.));assert(!one.evidence(.444).supported);
  // Native position cannot latch motion after newer compact evidence stops.
  Policy cancel(0.,0.,-1,Historical491128,OpposedAJointMotion);
  CompactMotion compact(0.,1);OutputMotion output(0.,1);bool stopped=false;
  for(int tick=0;tick<=maximum_ticks;++tick) {
    double now=tick*step;const double speed=!stopped && now>=.2 ? velocity_bin : 0.;
    compact.observe(now,2*tick+1,0.,raw(1,speed));cancel.observe(now,2*tick+1,0.,raw(1,speed));
    if(tick%4==0) { const double q=.04*std::max(0.,now-.2);output.observe(now,tick+1,q);cancel.observe_output(now,tick+1,q); }
    if(!stopped && compact.evidence(now).supported && output.evidence().sustained) {
      stopped=true;now+=.000125;cancel.observe(now,2*tick+2,0.,raw(1,0.));
    }
    const auto target=cancel.at_observed(tick,now);assert(target.reason!=OutputMotionOnset);
    if(target.phase==Done)break;
  }
  assert(stopped && cancel.reason()==NoOnset);
  Policy atomic(0.,0.,-1,Historical491128,OpposedAJointMotion);
  rejected([&]{atomic.at(0);});rejected([&]{atomic.at_observed(1,.002);});
  rejected([&]{atomic.at_observed(0,.00101);});
  assert(atomic.at_observed(0,0.).phase==Settle);
  Policy old(0.,0.,-1);rejected([&]{old.at_observed(0,0.);});assert(old.at(0).phase==Settle);
  std::cout<<"joint witness: "<<scenarios<<" direction/stream-disagreement/reserve/opposite cases; unique time-weighted100ms support,20ms terminal persistence, stale/gap/invalid/duplicate and pending cancellation checks passed\n";
}
