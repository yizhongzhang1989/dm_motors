#include "common_washout_damper.hpp"
#include <cassert>
#include <limits>
using surface_research::CommonWashoutDamper;
template<class F> void rejects(F f)
{
  bool caught=false;try {f();} catch(const std::invalid_argument &) {caught=true;}
  assert(caught);
}
int main()
{
  CommonWashoutDamper d;assert(d.update(1.,.04,.02)[0]==0.);
  double t=1.;std::array<double,2> out{};
  for(int i=0;i<200;++i) {
    t+=i%2?.001:.003;out=d.update(t,.04,.02);
    const double expected=-.06*std::tanh(.6*.03*(std::exp(-(t-1.)/.3)-std::exp(-(t-1.)/.03))/.06);
    assert(std::abs(out[0]-expected)<1e-14 && out[0]==out[1] && out[0]<0.);
  }
  assert(d.update(t,.04,.02)==out);
  rejects([&]{d.update(t,.05,.01);});rejects([&]{d.update(t-.001,0.,0.);});rejects([&]{d.update(t+.021,0.,0.);});
  assert(d.update(t,.04,.02)==out);
  for(int i=0;i<6000;++i) {t+=.002;out=d.update(t,.04,.02);}
  assert(std::abs(out[0])<1e-14); // Held common velocity has no residual drag.
  d.reset();assert(d.update(0.,0.,0.)[0]==0.);
  for(int i=1;i<1000;++i) {const double v=.4*std::sin(.03*i);out=d.update(i*.002,v,-v);assert(out[0]==0. && out[1]==0.);}
  CommonWashoutDamper positive,negative;
  for(int i=0;i<1000;++i) {
    const double v=.8*std::sin(.02*i);const auto a=positive.update(i*.002,v,v),b=negative.update(i*.002,-v,-v);
    assert(a[0]==a[1] && a[0]==-b[0] && std::abs(a[0])<=.06);
  }
  d.reset();d.update(0.,0.,0.);
  for(double invalid:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    rejects([&]{d.update(invalid,0.,0.);});rejects([&]{d.update(.002,invalid,0.);});rejects([&]{d.update(.002,0.,invalid);});
  }
  rejects([&]{d.update(-1.,0.,0.);});rejects([&]{d.update(.02,1.7e308,1.7e308);});
  assert(d.update(.002,0.,0.)[0]==0.);
}
