// Compile against the isolated candidate headers and core, never installed code.
#include <dm_motor_bilateral_control/ordinary_k20_research_profile.hpp>
#include <cassert>
#include <cmath>
#include <limits>
#include <iostream>
#define SpringResponse FrozenSpringResponse
#include "/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/surface-tunable-node-build001/source/include/dm_motor_bilateral_control/spring_response.hpp"
#undef SpringResponse
using namespace dm_motor_bilateral_control;
namespace profile=ordinary_k20_research;
template<class F> void rejects(F call) {
  bool rejected=false;
  try {call();} catch (const std::invalid_argument &) {rejected=true;}
  assert(rejected);
}
int main() {
  Settings settings; settings.control_mode=ControlMode::DifferentialTorque;
  settings.stiffness=1000.;settings.local_damping=.5;settings.coupling_damping=.25;
  settings.friction_compensation_fraction=0.;settings.research_margin_064=true;
  profile::Shape shape{.075,1.5,0.,.02,1.,.08};
  assert(profile::selected(profile::hf75_profile));
  profile::validate_requested(settings,shape,500.,profile::hf75_profile);
  assert(native_gains(settings).kp==0. && native_gains(settings).kd==1.);
  for (double k : {20.,500.,999.,1001.,std::numeric_limits<double>::quiet_NaN()}) {
    auto s=settings;s.stiffness=k;
    rejects([&]{profile::validate_requested(s,shape,500.,profile::hf75_profile);});
  }
  for (double b : {.25,.4,.75}) {
    auto s=settings;s.local_damping=b;
    rejects([&]{profile::validate_requested(s,shape,500.,profile::hf75_profile);});
  }
  for (double d : {0.,.3,.35}) {
    auto s=settings;s.coupling_damping=d;
    rejects([&]{profile::validate_requested(s,shape,500.,profile::hf75_profile);});
  }
  for (double ratio : {.05,.1,std::numeric_limits<double>::quiet_NaN()}) {
    auto sh=shape;sh.ratio=ratio;
    rejects([&]{profile::validate_requested(settings,sh,500.,profile::hf75_profile);});
  }
  auto sh=shape;sh.transition_time=1.;
  rejects([&]{profile::validate_requested(settings,sh,500.,profile::hf75_profile);});
  auto s=settings;s.research_margin_064=false;
  rejects([&]{profile::validate_requested(s,shape,500.,profile::hf75_profile);});
  // The generic/current profile still requires HF50 at K1000.
  rejects([&]{profile::validate_requested(settings,shape,500.,profile::tunable_profile);});
  sh=shape;sh.ratio=.05;
  profile::validate_requested(settings,sh,500.,profile::tunable_profile);
  unsigned parity=0;
  for (double k : {20.,50.,300.,301.,500.,595.,750.,930.,1000.}) {
    auto prior=FrozenSpringResponse::selected_range(k,true);
    auto current=SpringResponse::selected_range(k,true);
    assert(prior.ratio()==current.ratio() && prior.transition_time()==current.transition_time());
    for (unsigned j=0;j<1000;++j) {
      const double e=.001*std::sin(.037*j)+.0001*std::cos(.19*j);
      assert(prior.update(e,10.+.002*j,.02)==current.update(e,10.+.002*j,.02));++parity;
    }
  }
  auto candidate=SpringResponse::selected_k1000_hf75();
  assert(candidate.ratio()==.075 && candidate.transition_time()==1.5);
  double previous=.001,slow=previous;
  assert(candidate.update(previous,0.,.02)==previous);
  for (unsigned j=1;j<=20000;++j) {
    const double e=j<1000 ? .001*std::sin(.037*j) : .0002;
    const double a=.002/3.;slow=((1.-a)*slow+a*(e+previous))/(1.+a);
    const double expected=.075*e+.925*slow;
    assert(std::abs(candidate.update(e,.002*j,.02)-expected)<1e-14);
    assert(candidate.update(e,.002*j,.02)==candidate.output());previous=e;
  }
  assert(std::abs(1000.*candidate.output()-.2)<1e-9);
  rejects([&]{candidate.update(0.,39.,.02);});
  rejects([&]{candidate.update(0.,40.1,.02);});
  candidate.reset();assert(candidate.update(-.002,50.,.02)==-.002);
  std::cout<<parity<<" exact old-profile samples; fixed admission, original initialization, independent recurrence and DC checks passed\n";
}
