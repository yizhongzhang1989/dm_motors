#include "motion_gated_free_integral.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using Filter=surface_research::MotionGatedFreeIntegral;
static void close(double a,double b) {assert(std::abs(a-b)<1e-12);}
template<class F> void rejected(Filter& f,F action) {
  auto before=f.state();bool threw=false;
  try {action();} catch (const std::invalid_argument&) {threw=true;}
  assert(threw);auto after=f.state();
  assert(before.integral==after.integral && before.event_time==after.event_time &&
    before.events==after.events && before.motion_sign==after.motion_sign);
}
int main() {
  // Large B error alone, a stuck A, and slow A drift cannot renew permission.
  for (double drift : {0.,.001}) {
    Filter f;
    for(int k=0;k<=1000;++k) {
      auto s=f.update(k*.002,k*.002*drift,.1,0.,1);
      assert(!s.permitted && s.integral==0. && s.events==0);
    }
  }
  // Analytic trapezoidal integration, mirrored error, and reversed coupling.
  for(int sign : {-1,1}) for(int direction : {-1,1}) {
    Filter f;f.update(0,0,sign*.01,0,direction);
    auto s=f.update(.002,sign*.003,sign*.01,0,direction);
    assert(s.permitted && s.events==1);close(s.integral,0.);
    s=f.update(.004,sign*.003,sign*.02,0,direction);
    close(s.integral,direction*sign*.003);
    auto again=f.update(.004,sign*.003,sign*.02,0,direction);
    close(again.integral,s.integral);assert(again.events==1);
    for(int k=3;k<=150;++k) {
      s=f.update(k*.002,sign*.003,sign*.02,0,direction);
      assert(std::abs(s.integral)<=.2);
    }
    close(s.integral,direction*sign*.2);
    s=f.update(.302,sign*.003,sign*.02,0,direction);
    assert(!s.permitted && s.integral==0. && s.events==1);
  }
  {
    Filter f;f.update(0,0,.1,0,1);f.update(.002,.003,.1,0,1);
    assert(f.update(.004,.003,.1,0,1).integral>0.);
    auto s=f.update(.006,0.,-.1,0,1);
    assert(s.motion_sign==-1 && s.events==2 && s.integral==0.);
    assert(f.update(.008,0.,-.1,0,1).integral<0.);
    assert(f.update(.010,0.,.1,0,1).integral==0.); // B overrun/error reversal
    f.update(.012,-.003,-.1,0,1);
    assert(f.update(.014,-.003,-.1,0,1).integral<0.);
    s=f.update(.016,-.003,-.1,.000001,1);
    assert(!s.permitted && s.integral==0.);
    s=f.update(.018,-.003,-.1,0,1);assert(!s.permitted && s.integral==0.);
    f.reset();assert(f.state().events==0 && !f.state().permitted);
  }
  {
    Filter f;f.update(1,1,.1,0,1);f.update(1.002,1.003,.1,0,1);
    rejected(f,[&]{f.update(1.002,1.004,.1,0,1);});
    rejected(f,[&]{f.update(1.001,1.003,.1,0,1);});
    rejected(f,[&]{f.update(1.024,1.003,.1,0,1);});
    rejected(f,[&]{f.update(1.004,1.003,.1,0,-1);});
    rejected(f,[&]{f.update(1.004,1.003,.1,-.01,1);});
    rejected(f,[&]{f.update(1.004,1.003,std::numeric_limits<double>::infinity(),0,1);});
    // Prove rejected timestamps did not poison the subsequent valid interval.
    close(f.update(1.004,1.003,.1,0,1).integral,.02);
  }
  // A new event after expiry creates a fresh zero state, not a bridged integral.
  {
    Filter f;f.update(0,0,.1,0,1);f.update(.002,.003,.1,0,1);
    for(int k=2;k<151;++k)f.update(k*.002,.003,.1,0,1);
    auto s=f.update(.302,.006,.1,0,1);
    assert(s.permitted && s.events==2 && s.integral==0.);
  }
  // Continuous-unwind contrast: analytically retain force across zero error,
  // unwind without reversing it, and retain every finite-permission boundary.
  for(int direction : {-1,1}) for(int sign : {-1,1}) {
    Filter f(false);
    for(int repeat=0;repeat<2;++repeat) {
      f.update(0,0,sign*.1,0,direction);
      f.update(.002,sign*.003,sign*.1,0,direction);
      close(f.update(.004,sign*.003,sign*.1,0,direction).integral,direction*sign*.02);
      close(f.update(.006,sign*.003,-sign*.1,0,direction).integral,direction*sign*.02);
      close(f.update(.008,sign*.003,-sign*.1,0,direction).integral,0.);
      close(f.update(.010,sign*.003,-sign*.1,0,direction).integral,0.);
      f.update(.012,sign*.003,sign*.1,0,direction);
      assert(std::abs(f.update(.014,sign*.003,sign*.1,0,direction).integral)>0.);
      close(f.update(.016,sign*.003,sign*.1,.01,direction).integral,0.);
      f.reset();
    }
    f.update(0,0,sign*.1,0,direction);f.update(.002,sign*.003,sign*.1,0,direction);
    for(int k=2;k<151;++k)f.update(k*.002,sign*.003,sign*.1,0,direction);
    close(f.state().integral,sign*direction*.2);
    assert(!f.update(.302,sign*.003,sign*.1,0,direction).permitted);
    close(f.state().integral,0.);
  }
  std::cout<<"motion-gated integral temporal, direction, expiry, rejection and continuous-unwind checks passed\n";
}
