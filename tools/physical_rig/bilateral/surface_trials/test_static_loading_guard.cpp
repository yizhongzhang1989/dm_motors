#include "static_loading_guard.hpp"
#include <algorithm>
#include <cassert>
#include <limits>
#include <iostream>

int main()
{
  using surface_research::admit_static_loading;
  using surface_research::static_loading_bound;
  const double kp=82.5*500/4095.,kd=164.5*5/4095.;
  assert(admit_static_loading(11.24,0,kp,kd,0,11.20,.08,.002)<.70);
  const auto rejected=[&](double p,double velocity,double age) {
    try {admit_static_loading(p,0,kp,kd,0,11.24,velocity,age);return false;}
    catch(const std::runtime_error &) {return true;}
  };
  assert(rejected(11.36,0,.002)); // Original .12-rad command with C held.
  assert(rejected(11.24,0,.006));assert(rejected(11.24,0,-.001));
  assert(rejected(11.24,.50001,.002));assert(rejected(12.51,0,.002));
  assert(rejected(std::numeric_limits<double>::quiet_NaN(),0,.002));
  // Independent actual MIT truncation, including its negative zero v/FF.
  const auto decode=[](double x,double lo,double hi,unsigned maximum) {
    const auto code=unsigned((x-lo)/(hi-lo)*maximum);
    return double(code)*(hi-lo)/maximum+lo;
  };
  unsigned checked=0;
  for(double offset:{-.060,-.040,0.,.040,.060}) for(double velocity:{-.2,0.,.2})
  for(double age:{0.,.002,.0059}) for(double drift:{-1.,1.}) {
    const double p=11.24+offset;
    const double actual=decode(kp,0,500,4095)*(decode(p,-12.5,12.5,65535)-(11.24+drift*.5*age))+
      decode(kd,0,5,4095)*(decode(0,-50,50,4095)-velocity)+decode(0,-10,10,4095);
    assert(std::abs(actual)<=static_loading_bound(p,0,kp,kd,0,11.24,velocity,age));++checked;
  }
  std::cout<<"static loading guard: blocked/stale/invalid rejection and "<<checked<<" independent codec bounds passed\n";
}
