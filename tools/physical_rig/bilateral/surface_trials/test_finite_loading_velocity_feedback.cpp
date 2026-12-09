#include "finite_loading_velocity_feedback.hpp"
#include <array>
#include <cassert>
#include <iostream>
#include <limits>

using Feedback=surface_research::FiniteLoadingVelocityFeedback;
bool close(double a,double b,double tol=1e-10) {return std::abs(a-b)<=tol;}
template<class F> void rejects(F f) {
  bool rejected=false;try {f();}catch(const std::invalid_argument&){rejected=true;}
  assert(rejected);
}
int main() {
  // Equal motion, independent absolute offsets: no added effort.
  for(int sign:{-1,1}) {
    Feedback c;
    for(int i=0;i<4000;++i) {
      double t=i*.002,q=sign*.02*t;
      auto v=c.update(t,t,10.+q,9.+q,t,.2979242979242979);
      assert(close(v.correction,0.) && close(v.requested,.2979242979242979));
    }
  }
  // Exact preceding-input hold: a newly observed step does not propagate
  // retroactively through the position filter.
  {
    Feedback c;c.update(0,0,10,9,0,.2);
    auto a=c.update(.002,.002,10.0001,9,.002,.2);
    assert(close(a.measured_velocity,.001) && close(a.correction,-.002));
    auto b=c.update(.004,.004,10.0001,9,.004,.2);
    assert(close(b.measured_velocity,.001*std::exp(-.002/Feedback::tau)));
    assert(close(b.correction,-2*b.measured_velocity));
  }
  // A constant velocity mismatch has finite steady feedback; no accumulated
  // position-error torque. Account analytically for discrete ZOH sampling.
  for(int sign:{-1,1}) {
    Feedback c;Feedback::Output v{};
    for(int i=0;i<4000;++i) {double t=i*.002;v=c.update(t,t,10.+sign*.01*t,9.+sign*.02*t,t,.2);}
    const double expected=sign*.01*.002/(Feedback::tau*(-std::expm1(-.002/Feedback::tau)));
    assert(close(v.reference_velocity-v.measured_velocity,expected));
    assert(close(v.correction,2*expected));
  }
  // Correction magnitude/slew and final source FF bounds, both directions.
  for(int sign:{-1,1}) {
    Feedback c;double prior=0.;bool limited=false;
    for(int i=0;i<500;++i) {
      double t=i*.002;auto v=c.update(t,t,10.,9.+sign*.5*t,t,sign*.35);
      assert(std::abs(v.correction)<=.1+1e-12 && std::abs(v.requested)<=.4+1e-12);
      assert(std::abs(v.correction-prior)<=.002+1e-12);prior=v.correction;limited|=v.limited;
    }
    assert(limited && close(prior,sign*.05));
  }
  // Repeated timestamps are idempotent; rejected calls leave state unchanged.
  {
    Feedback c;c.update(1,1,10.,9.,0.,.2);
    auto good=c.update(1.002,1.002,10.0001,9.,.002,.2);
    auto again=c.update(1.002,1.002,10.0001,9.,.002,.2);
    assert(good.requested==again.requested);
    const auto before=c;
    rejects([&]{c.update(1.002,1.002,10.0002,9.,.002,.2);});
    rejects([&]{c.update(1.004,1.002,10.0002,9.,.004,.2);});
    rejects([&]{c.update(1.003,1.004,10.0001,9.,.003,.2);});
    rejects([&]{c.update(1.003,1.,10.0001,9.,.003,.2);});
    rejects([&]{c.update(1.03,1.03,10.0001,9.,.03,.2);});
    rejects([&]{c.update(1.004,1.004,10.0001,9.,26.,.2);});
    rejects([&]{c.update(1.004,1.004,10.0001,9.,.004,.400001);});
    rejects([&]{c.update(1.004,1.004,std::numeric_limits<double>::quiet_NaN(),9.,.004,.2);});
    auto d=before;auto expected=d.update(1.004,1.004,10.0001,9.,.004,.2);
    auto observed=c.update(1.004,1.004,10.0001,9.,.004,.2);
    assert(expected.requested==observed.requested);
    c.withdraw();rejects([&]{c.update(1.006,1.006,10.,9.,.006,.2);});
    c.reset();assert(c.update(0,0,10.,9.,0.,0.).requested==0.);
  }
  // Static error or a stationary hold does not accumulate a drive term.
  {
    Feedback c;
    for(int i=0;i<1000;++i)assert(c.update(i*.002,i*.002,10.,9.1,i*.002,.3).requested==.3);
  }
  std::cout << "finite loading velocity feedback: analytic dynamics, limits, chronology, rollback, withdraw PASS\n";
}
