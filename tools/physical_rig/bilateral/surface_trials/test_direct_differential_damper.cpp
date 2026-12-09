#include "direct_differential_damper.hpp"
#include <cassert>
#include <limits>
using surface_research::DirectDifferentialDamper;
template<class F> void rejects(F f)
{
  bool caught=false;try {f();} catch(const std::invalid_argument &) {caught=true;}
  assert(caught);
}
int main()
{
  DirectDifferentialDamper d,mirror;
  assert(d.update(0.,.1,-.1)[0]==0.);
  assert(mirror.update(0.,-.1,.1)[0]==0.);
  double t=0.;
  for(int i=1;i<2000;++i) {
    t+=i%2?.001:.003;
    const double a=.2*std::sin(i*.1),b=.08*std::cos(i*.3);
    const auto out=d.update(t,a,b),other=mirror.update(t,-a,-b);
    assert(out[0]==-out[1] && out[0]==-other[0]);
    assert(out[0]*(a-b)<=0. && std::abs(out[0])<=.1);
    assert(d.update(t,a,b)==out);
    rejects([&]{d.update(t,a+.01,b);});
    assert(d.update(t,a,b)==out);
  }
  assert(d.update(t+.002,0.,0.)[0]==0.);
  assert(d.update(t+.004,.4,.4)[0]==0.);
  rejects([&]{d.update(t,0.,0.);});
  rejects([&]{d.update(t+.03,0.,0.);});
  d.reset();assert(d.update(0.,0.,0.)[0]==0.);
  const auto pos=d.update(.002,.1,0.);
  const auto neg=d.update(.004,-.1,0.);
  assert(pos[0]<-.09 && neg[0]==-pos[0]);
  for(double invalid:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    rejects([&]{d.update(invalid,0.,0.);});
    rejects([&]{d.update(.006,invalid,0.);});
    rejects([&]{d.update(.006,0.,invalid);});
  }
  rejects([&]{d.update(-1.,0.,0.);});
  rejects([&]{d.update(.006,1e308,-1e308);});
  rejects([&]{d.update(.006,1e308,0.);});
  assert(d.update(.006,0.,0.)[0]==0.);
}
