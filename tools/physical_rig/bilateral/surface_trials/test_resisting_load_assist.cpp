#include "resisting_load_assist.hpp"
#include <cassert>
#include <iostream>
#include <limits>

using Assist = surface_research::ResistingLoadAssist;
template<class F> void rejects(F f)
{
  bool rejected = false;
  try {f();} catch (const std::invalid_argument &) {rejected = true;}
  assert(rejected);
}
int main()
{
  Assist a;
  for (int i=0; i<=1000; ++i) {
    const double t=i*.002, d=(i%2)*Assist::position_bin;
    assert(a.update(t,{7.+d,-334.+d},.5,.5)==0.);
  }
  a.reset();
  for (int i=0; i<=1000; ++i) {
    const double t=i*.002;
    assert(a.update(t,{7.+.02*t,-334.},.5,.5)==0.);
  }
  a.reset();
  Assist negative;
  double last=0.;
  for (int i=0; i<=1000; ++i) {
    const double t=i*.002;
    const double value=a.update(t,{7.+.02*t,-334.+.02*t},-.2,.5);
    const double opposite=negative.update(t,{7.-.02*t,-334.-.02*t},.2,.5);
    assert(std::abs(value+opposite)<1e-10 && value>=0. && value<=.03);
    if (i<60) {assert(value==0.);}
    if (i>=60) {
      const double expected=.03*std::tanh(.5*.2*(1.-std::exp(-t/.05))/.03);
      assert(std::abs(value-expected)<1e-10);
    }
    last=value;
  }
  assert(last>.029);
  // An instantaneous load change at the same acquisition time cannot advance
  // the history or load filter. Changed position at that time is rejected.
  assert(a.update(2.,{7.04,-333.96},0.,.5)==last);
  rejects([&]{a.update(2.,{7.0401,-333.96},-.2,.5);});
  rejects([&]{a.update(2.021,{7.04,-333.96},-.2,.5);});
  rejects([&]{a.update(1.999,{7.04,-333.96},-.2,.5);});
  for (int i=1; i<=100; ++i) {
    const double t=2.+i*.002;
    const double v=a.update(t,{7.04,-333.96},-.2,.5);
    assert(v>=0. && v<=last+1e-10);
    if (i>=60) {assert(v==0.);}
    last=v;
  }
  a.reset();
  assert(a.update(5.,{7.,-334.},10.,.5)==0.);
  for (int i=1; i<=100; ++i) {
    const double t=5.+i*.002;
    assert(a.update(t,{7.+.02*(t-5.),-334.+.02*(t-5.)},.2,0.)==0.);
  }
  Assist zero;
  for (int i=0; i<=1000; ++i) {
    const double t=i*.002;
    assert(zero.update(t,{7.+.02*t,-334.+.02*t},0.,.5)==0.);
  }
  Assist assisting;
  for (int i=0; i<=1000; ++i) {
    const double t=i*.002;
    assert(assisting.update(t,{7.+.02*t,-334.+.02*t},.2,.5)==0.);
  }
  // Signed zero-mean load must cancel before the opposing-load gate. The
  // absolute-load predecessor would retain its rectified mean instead.
  Assist alternating;
  double maximum_tail=0.;
  for (int i=0; i<=5000; ++i) {
    const double t=i*.002;
    const double v=alternating.update(t,{7.+.02*t,-334.+.02*t},(i%2 ? .2 : -.2),.5);
    if (i>1000) {maximum_tail=std::max(maximum_tail,std::abs(v));}
  }
  assert(maximum_tail<.0021);
  Assist invalid;
  rejects([&]{invalid.update(-.1,{0.,0.},0.,.5);});
  rejects([&]{invalid.update(0.,{0.,0.},0.,1.51);});
  rejects([&]{invalid.update(0.,{0.,0.},std::numeric_limits<double>::quiet_NaN(),.5);});
  std::cout << "11 groups passed: opposing vs assisting load, signed cancellation, quiet, one-axis, signed analytic response, duplicate, clock, stop, reset, zero load/gain, invalid\n";
}
