#include "motion_dither.hpp"
#include <cassert>
#include <iostream>
#include <limits>

using surface_research::MotionDither;
template<class F> void rejects(F f)
{
  bool caught=false;
  try {f();} catch (const std::invalid_argument &) {caught=true;}
  assert(caught);
}

int main()
{
  MotionDither d;
  // Stationary and unresolved sub-bin movement cannot start the carrier.
  for (int i=0;i<2000;++i) {
    assert(d.update(i*.001,10.)==0.);
  }
  d.reset();
  for (int i=0;i<2000;++i) {
    assert(d.update(i*.001,10.+.4*MotionDither::position_bin*std::sin(i))==0.);
  }
  // A full envelope has bounded amplitude, zero cycle mean, and direction symmetry.
  d.reset(); MotionDither reverse;
  double sum=0., peak=0.;
  for (int i=0;i<2000;++i) {
    const double t=i*.001, out=d.update(t,10.+.02*t);
    assert(std::abs(out)<=.18);
    assert(std::abs(out-reverse.update(t,10.-.02*t))<1e-12);
    if (i>=1000) {sum+=out; peak=std::max(peak,std::abs(out));}
  }
  assert(std::abs(sum)<1e-10 && peak>.179);
  // Once master motion ends, a 120ms history plus 50ms ramp must expire.
  for (int i=2000;i<2400;++i) {
    const double out=d.update(i*.001,10.+.02*1.999);
    if (i>=2170) {assert(out==0.);}
  }
  d.reset(); assert(d.update(5.,10.)==0.);
  assert(d.update(5.,10.)==0.);
  rejects([&]{d.update(5.,11.);});
  rejects([&]{d.update(4.99,10.);});
  rejects([&]{d.update(5.021,10.);});
  rejects([&]{d.update(-1.,10.);});
  rejects([&]{d.update(5.001,std::numeric_limits<double>::quiet_NaN());});
  rejects([&]{d.update(std::numeric_limits<double>::infinity(),10.);});
  // Restart is independent of the retired phase/history.
  d.reset(); MotionDither fresh;
  for (int i=0;i<1000;++i) {
    const double t=100.+i*.001, p=-2.+.02*i*.001;
    assert(d.update(t,p)==fresh.update(t,p));
  }
  std::cout << "motion_dither: 12 behavior groups passed\n";
}
