#include "dual_rate_spring.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using namespace surface_research;
static void near(double a,double b) {assert(std::abs(a-b)<2e-13);}

int main() {
  // Two independent clocks, irregular native intervals, constant fast updates.
  for(double ratio:{1.,.35,.175,.1,.05})for(double tau:{.5,1.5}) {
    DualRateSpring filter(ratio,tau);double expected=0.,previous=0.;
    std::int64_t last_native=0;double native=0.;
    for(int i=0;i<10000;++i) {
      const std::int64_t now=1'000'000'000LL+i*2'000'000LL;
      const bool fresh=i==0 || i%5==0 || i%5==3;
      const auto native_time=fresh ? now-1'000'000 : last_native;
      if(fresh)native=.001*std::sin(i*.003);
      const double fast=.002*std::sin(i*.005);
      if(i && fresh) {
        const double a=(native_time-last_native)*1e-9/(2*tau);
        expected=((1-a)*expected+a*(native+previous))/(1+a);previous=native;
      }
      auto out=filter.update({now,now-500'000,native_time,fast,native,1.});
      assert(out.first_zero==(i==0));assert(out.slow_advanced==(i>0 && fresh));
      near(out.slow_state,expected);
      near(out.shaped_error,i ? ratio*fast+(1-ratio)*expected : 0.);
      last_native=native_time;
    }
    // Equal constant displacements recover the full DC gain, including errors
    // much smaller than one compact position code. No deadzone or gain freeze.
    for(double e:{-.002,-.00001,0.,.00001,.002}) {
      filter.reset();last_native=1'000'000'000LL;
      for(int i=0;i<=30000;++i) {
        const std::int64_t now=1'000'000'000LL+i*2'000'000LL;
        if(i%4==0)last_native=now;
        auto out=filter.update({now,now,last_native,e,e,1.});
        if(i==30000)near(out.shaped_error,e);
      }
    }
  }
  DualRateSpring f(.05,1.5);
  DualRateSpringInput in{1'000'000'000,999'000'000,998'000'000,.01,.02,1.};
  assert(f.update(in).first_zero);
  in.now_ns+=8'000'000;in.compact_common_ns+=8'000'000;in.native_common_ns+=8'000'000;
  f.update(in);assert(f.slow_state()>0.);
  const auto saved=f;
  for(int bad=0;bad<8;++bad) {
    auto x=in;
    if(bad==0)x.now_ns-=1;
    if(bad==1)x.compact_common_ns=x.now_ns+1;
    if(bad==2)x.native_common_ns=x.now_ns-20'000'001;
    if(bad==3)x.native_common_ns-=1;
    if(bad==4)x.native_error+=.001;
    if(bad==5)x.compact_error+=.001;
    if(bad==6)x.contact_weight=1.1;
    if(bad==7)x.native_error=std::numeric_limits<double>::quiet_NaN();
    bool threw=false;try{f.update(x);}catch(const std::invalid_argument&){threw=true;}
    assert(threw && f.slow_state()==saved.slow_state() && f.previous_input()==saved.previous_input());
  }
  f.update(in);assert(f.slow_state()==saved.slow_state());
  // A genuinely new compact sample can retire the inactive branch even if
  // there is no new native pair. Reentry does not manufacture native samples.
  in.now_ns+=2'000'000;in.compact_common_ns+=2'000'000;in.contact_weight=0.;
  auto out=f.update(in);assert(out.inactive_reset && out.shaped_error==0. && f.slow_state()==0.);
  in.now_ns+=2'000'000;in.compact_common_ns+=2'000'000;in.contact_weight=.01;
  out=f.update(in);assert(!out.slow_advanced);near(out.shaped_error,.05*in.compact_error);
  in.now_ns+=4'000'000;in.compact_common_ns+=4'000'000;in.native_common_ns+=8'000'000;
  out=f.update(in);assert(out.slow_advanced && f.slow_state()>0.);
  f.reset();assert(!f.seen() && f.slow_state()==0.);
  assert(f.update(in).shaped_error==0.);
  std::cout<<"Dual-rate causal clock/Tustin, full small-error DC gain, inactive retirement, duplicate and invalid rollback checks passed\n";
}
