#include "slow_local_velocity_damper.hpp"
#include <cassert>
#include <limits>
using surface_research::SlowLocalVelocityDamper;
template<class F> void rejects(F f)
{
  bool caught=false;try {f();} catch(const std::invalid_argument &) {caught=true;}
  assert(caught);
}
int main()
{
  SlowLocalVelocityDamper d;assert((d.update(1.,.04,-.02)==std::array<double,2>{}));
  double t=1.;std::array<double,2> out{};
  for(int i=0;i<200;++i) {
    t+=i%2?.003:.001;out=d.update(t,.04,-.02);
    const double rise=1.-std::exp(-(t-1.)/.03);
    assert(std::abs(out[0]+.06*std::tanh(.6*.04*rise/.06))<1e-14);
    assert(std::abs(out[1]+.06*std::tanh(.6*(-.02)*rise/.06))<1e-14);
    assert(out[0]<0. && out[1]>0. && std::abs(out[0])<=.06 && std::abs(out[1])<=.06);
  }
  assert(d.update(t,.04,-.02)==out);
  rejects([&]{d.update(t,.05,-.02);});rejects([&]{d.update(t-.001,0.,0.);});rejects([&]{d.update(t+.021,0.,0.);});
  assert(d.update(t,.04,-.02)==out);
  for(int i=0;i<1000;++i) {t+=.002;out=d.update(t,0.,0.);}
  assert(std::abs(out[0])<1e-25 && std::abs(out[1])<1e-25);
  d.reset();assert((d.update(0.,0.,0.)==std::array<double,2>{}));out=d.update(.002,.1,.1);assert(out[0]==out[1] && out[0]<0.);
  SlowLocalVelocityDamper other;other.update(0.,0.,0.);auto mirror=other.update(.002,-.1,-.1);assert(mirror[0]==-out[0]);
  for(double invalid:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    rejects([&]{d.update(invalid,0.,0.);});rejects([&]{d.update(.004,invalid,0.);});rejects([&]{d.update(.004,0.,invalid);});
  }
  rejects([&]{d.update(-1.,0.,0.);});rejects([&]{d.update(.02,0.,1.7e308);});
  assert(d.update(.002,.1,.1)==out);
}
