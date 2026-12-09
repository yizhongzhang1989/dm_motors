#include "differential_velocity_damper.hpp"
#include <cassert>
#include <limits>
#include <iostream>

using surface_research::DifferentialVelocityDamper;
template<class F> void rejects(F f)
{
  bool rejected=false;
  try {f();} catch (const std::invalid_argument &) {rejected=true;}
  assert(rejected);
}
int main()
{
  DifferentialVelocityDamper d;
  auto y=d.update(1.,.04,-.01);
  assert(y[0]==0. && y[1]==0.);
  // Independent closed-form step response on irregular control intervals.
  double t=1.;
  for (int i=0;i<200;++i) {
    t+=(i%2 ? .003 : .001);
    y=d.update(t,.04,-.01);
    const double expected=-.1*std::tanh(3.*.05*(1.-std::exp(-(t-1.)/.03))/.1);
    assert(std::abs(y[0]-expected)<1e-13 && y[0]==-y[1]);
    assert(y[0]<0. && std::abs(y[0])<=.1);
  }
  auto duplicate=d.update(t,.04,-.01);
  assert(duplicate==y);
  rejects([&]{d.update(t,.05,-.01);});
  rejects([&]{d.update(t-.001,.04,-.01);});
  rejects([&]{d.update(t+.021,.04,-.01);});
  assert(d.update(t,.04,-.01)==y);  // Rejection did not advance state.
  d.reset();
  assert(d.update(0.,-.1,.1)[0]==0.);
  assert(d.update(.002,-.1,.1)[0]>0.);
  d.reset();
  for(int i=0;i<1000;++i) {
    const double common=.2*std::sin(i*.1);
    y=d.update(i*.002,common,common);
    assert(y[0]==0. && y[1]==0.);
  }
  DifferentialVelocityDamper positive, negative;
  for(int i=0;i<1000;++i) {
    const double v=.5*std::sin(i*.031);
    auto a=positive.update(i*.002,v,0.);
    auto b=negative.update(i*.002,-v,0.);
    assert(a[0]==-a[1] && a[0]==-b[0] && std::abs(a[0])<=.1);
  }
  // A held position / zero velocity does not retain a static force offset.
  for(int i=1000;i<2000;++i) {y=positive.update(i*.002,0.,0.);}
  assert(std::abs(y[0])<1e-25);
  for(double invalid:{std::numeric_limits<double>::quiet_NaN(),
                     std::numeric_limits<double>::infinity()}) {
    rejects([&]{d.update(invalid,0.,0.);});
    rejects([&]{d.update(2.,invalid,0.);});
    rejects([&]{d.update(2.,0.,invalid);});
  }
  rejects([&]{d.update(-1.,0.,0.);});
  d.reset();
  rejects([&]{d.update(0.,1e308,-1e308);});
  assert(d.update(0.,0.,0.)[0]==0.);
  rejects([&]{d.update(.02,1.5e308,0.);});
  assert(d.update(.002,0.,0.)[0]==0.);
  std::cout << "differential damper step, symmetry, clock, reset, DC and finite checks passed\n";
}
