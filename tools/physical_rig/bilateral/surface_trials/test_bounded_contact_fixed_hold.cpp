#include "bounded_contact_fixed_hold.hpp"
#include <cassert>
#include <functional>
#include <iostream>
#include <limits>
namespace h=surface_research::bounded_contact_fixed_hold;
namespace b=surface_research::bounded_k200_contact;
int main() {
  size_t checks=0,negatives=0;
  auto reject=[&](const std::function<void()>& f) {
    bool caught=false;try{f();}catch(const std::runtime_error&){caught=true;}
    assert(caught);++negatives;
  };
  const double kp=b::gain(246),nominal=b::center(49900),q=b::center(50000);
  h::Reference live;
  for (double t:{0.,1.,5.,9.998}) {
    const auto x=live.govern(t,true,nominal,q,0.,.001,kp);
    const auto old=b::govern(nominal,q,0.,.001,kp);
    assert(x.output.position==old.position && x.output.bound==old.bound);
    assert(x.output.limited==old.limited && !x.hold_active && !live.latched);++checks;
  }
  // A proposal that is never published must leave live state unchanged.
  auto deferred=live;const auto first=deferred.govern(10.,true,nominal,q,0.,.001,kp);
  assert(!live.latched && live.last_plan_elapsed==9.998 && deferred.latched);++checks;
  const auto original=b::govern(nominal,q,0.,.001,kp);
  assert(first.output.position==original.position && first.output.bound==original.bound);++checks;
  live=deferred;const double latch=live.position;
  assert(latch>nominal && live.latched_elapsed==10.);++checks;
  // Repeated inward measured creep must not drag the intended hold reference.
  for (int i=1;i<2500;++i) {
    const double measured=q-std::min(i/100,30)*b::bin;
    const auto x=live.govern(10.+i/500.,true,nominal,measured,0.,.001,kp);
    assert(live.position==latch && x.requested==latch && x.hold_active);
    const auto oracle=b::govern(latch,measured,0.,.001,kp);
    assert(x.output.position==oracle.position && x.output.bound==oracle.bound);
    assert(x.output.bound<=.65);++checks;
  }
  // The beginning of withdrawal must not restore the deeper original target.
  auto begin=live.govern(15.5,true,nominal,q-30*b::bin,0.,.001,kp);
  assert(begin.requested==latch && begin.hold_active);++checks;
  const auto crossing=b::center(int(std::floor((latch+12.5)/b::bin))+1);
  auto out=live.govern(17.,true,crossing,q-30*b::bin,0.,.001,kp);
  auto exact=b::govern(crossing,q-30*b::bin,0.,.001,kp);
  assert(!out.hold_active && out.requested==crossing && out.output.position==exact.position);
  assert(out.output.bound==exact.bound && out.output.limited==exact.limited);++checks;
  reject([&]{live.govern(16.,true,crossing,q,0.,.001,kp);});
  reject([&]{live.govern(0.,false,nominal,q,0.,.001,kp);});
  const double nan=std::numeric_limits<double>::quiet_NaN();
  for(double t:{-1.,26.,nan})reject([&]{h::Reference x;x.govern(t,true,nominal,q,0.,.001,kp);});
  for(double p:{nan,12.5,-12.6,b::center(49900)+.1*b::bin})
    reject([&]{auto x=live;x.govern(18.,true,p,q,0.,.001,kp);});
  for(double age:{-.001,.006,nan})
    reject([&]{auto x=live;x.govern(18.,true,nominal,q,0.,age,kp);});
  for(double v:{.501,nan})reject([&]{auto x=live;x.govern(18.,true,nominal,q,v,.001,kp);});
  reject([&]{h::Reference x;x.govern(1.,false,nominal,q,0.,.001,kp);});
  reject([&]{auto x=live;x.govern(18.,true,nominal,q,0.,.001,30.);});
  // Disabled probes use the original calculation and cannot latch.
  h::Reference probe;auto p=probe.govern(0.,false,q,q,0.,.001,kp);
  assert(!probe.latched && !p.hold_active && p.requested==q);++checks;
  std::cout<<"{\"checks\":"<<checks<<",\"negative_cases\":"<<negatives
           <<",\"hardware_admission\":false}\n";
}
