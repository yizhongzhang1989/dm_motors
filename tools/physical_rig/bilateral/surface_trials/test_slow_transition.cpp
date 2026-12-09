#include "dm_motor_bilateral_control/spring_response.hpp"
#include <cassert>
#include <cmath>
#include <limits>
using dm_motor_bilateral_control::SpringResponse;

int main()
{
  for (const double k : {20.,300.,301.,399.9,500.,750.,999.,1000.}) {
    auto selected=SpringResponse::selected_slow_transition(k);
    auto original=SpringResponse::selected_range(k,true);
    const double tau=k<=300.? .5 : k<500.? .5+(k-300.)/400. : 1.+(k-500.)/1000.;
    assert(selected.transition_time()==tau && selected.ratio()==original.ratio());
    assert(original.transition_time()==.5+std::max(0.,k-500.)/500.);
    selected.update(0,0,.1);double z=0.,previous=0.;
    for (int i=1;i<=20000;++i) {
      const double e=.001,t=.002*i,a=.002/(2*tau);
      z=((1-a)*z+a*(e+previous))/(1+a);previous=e;
      const double expected=selected.ratio()*e+(1-selected.ratio())*z;
      assert(std::abs(selected.update(e,t,.1)-expected)<1e-14);
    }
    assert(std::abs(selected.output()-.001)<1e-12); // All retain the DC spring gain.
    selected.reset();assert(selected.update(.002,0,.1)==.002);
    assert(selected.update(-.002,0,.1)==.002); // Duplicate clock cannot change state.
  }
  for (const double k : {20.,300.,1000.}) {
    auto old=SpringResponse::selected_range(k,true),fresh=SpringResponse::selected_slow_transition(k);
    for (int i=0;i<20000;++i) {
      const double t=.002*i,e=.002*std::sin(12.3*t)*std::cos(.7*t);
      assert(old.update(e,t,.1)==fresh.update(e,t,.1));
    }
  }
  for (const double k : {-1.,19.99,1000.01,std::numeric_limits<double>::quiet_NaN()}) {
    bool caught=false;try {SpringResponse::selected_slow_transition(k);}catch(const std::exception&){caught=true;}assert(caught);
  }
}
