#include "dm_motor_bilateral_control/spring_response.hpp"
#include <cassert>
#include <cmath>
#include <limits>

using dm_motor_bilateral_control::SpringResponse;
template<class Fn> void rejected(Fn fn)
{
  bool caught=false;try {fn();} catch (const std::exception &) {caught=true;}assert(caught);
}

int main()
{
  const double q=25./65535.;
  for (const double k : {20.,500.,1000.}) {
    const double r=(k==20.?35.:50.)/k, tau=k==1000.?1.5:.5;
    for (const double margin : {q,2*q}) {
      SpringResponse original(r,tau), candidate(r,tau);
      candidate.select_interval_memory(margin);
      // Sub-bin alternating observations must not repeatedly erase slow memory.
      for (int i=0;i<20000;++i) {
        const double e=i%2?q:0., t=.002*i;
        assert(original.update(e,t,.1)==candidate.update(e,t,.1));
      }
      candidate.reset(); candidate.update(0,0,.1);
      assert(candidate.update(.1,0,.1)==0);
      for (int i=1;i<20000;++i) {
        const double t=.002*i,e=.003*std::sin(12.3*t)*std::cos(.7*t);
        const double y=candidate.update(e,t,.1), z=candidate.filtered();
        assert(z>=std::min(0.,e-margin) && z<=std::max(0.,e+margin));
        if (std::abs(e)>margin) assert(y*e>=0.);
      }
      rejected([&]{candidate.select_interval_memory(0);});
      rejected([&]{candidate.update(1,0,.1);});
      rejected([&]{candidate.update(1,41.,.1);});
      candidate.reset(); candidate.update(0,0,.1);
      for (int i=1;i<=int(20*tau/.002);++i) candidate.update(.001,.002*i,.1);
      assert(std::abs(candidate.output()-.001)<1e-10);
    }
  }
  SpringResponse unused(.1,.5);
  rejected([&]{unused.select_interval_memory(-1.);});
  rejected([&]{unused.select_interval_memory(3*q);});
  rejected([&]{unused.select_interval_memory(std::numeric_limits<double>::quiet_NaN());});
  rejected([]{surface_research::interval_spring_memory(1,0,-1);});
}
