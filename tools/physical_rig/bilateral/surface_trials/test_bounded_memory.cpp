#include "dm_motor_bilateral_control/spring_response.hpp"
#include <cassert>
#include <cmath>
#include <limits>

using dm_motor_bilateral_control::SpringResponse;

template<class Fn> void rejected(Fn fn)
{
  bool caught=false;
  try {fn();} catch (const std::exception &) {caught=true;}
  assert(caught);
}

int main()
{
  for (const double k : {20.,500.,1000.}) {
    const double r=(k==20.?35.:50.)/k, tau=k==1000.?1.5:.5;
    SpringResponse a(r,tau), b(r,tau);
    assert(!a.bounded_memory());
    a.select_bounded_memory(true); b.select_bounded_memory(true);
    assert(a.update(0,0,.1)==0);
    assert(a.update(.1,0,.1)==0);  // Duplicate time keeps the prior observation.
    b.update(0,0,.1);
    for (int i=1;i<=20000;++i) {
      const double t=.002*i, e=.003*std::sin(12.3*t)*std::cos(.7*t);
      const double y=a.update(e,t,.1), z=b.update(-e,t,.1);
      assert(std::abs(y+z)<1e-15);
      assert(y*e>=0.);
      assert(a.filtered()>=std::min(0.,e) && a.filtered()<=std::max(0.,e));
      assert(std::abs(y)<=std::max(1.,r)*std::abs(e)+1e-15);
      assert(std::abs(y)>=std::min(1.,r)*std::abs(e)-1e-15);
    }
    assert(a.update(0,40.002,.1)==0 && a.filtered()==0);
    rejected([&]{a.select_bounded_memory(false);});
    rejected([&]{a.update(1,40.001,.1);});
    rejected([&]{a.update(1,41.,.1);});
    rejected([&]{a.update(std::numeric_limits<double>::quiet_NaN(),40.004,.1);});
    assert(a.filtered()==0);
    a.reset(); assert(a.bounded_memory());
    assert(a.update(0,0,.1)==0);
    for (int i=1;i<=int(20*tau/.002);++i) a.update(.001,.002*i,.1);
    assert(std::abs(a.output()-.001)<1e-10);  // Full nominal DC gain after held error.
    a.reset(); assert(a.update(-.002,0,.1)==-.002);  // Existing initial-state contract.
  }
  SpringResponse parallel(.025,.5,60.,.04);
  rejected([&]{parallel.select_bounded_memory(true);});
  rejected([]{surface_research::bounded_spring_memory(1,std::numeric_limits<double>::infinity());});
  rejected([]{surface_research::bounded_spring_memory(std::numeric_limits<double>::infinity(),1);});
}
