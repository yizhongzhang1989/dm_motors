// Link the exact private node core archive, also used by the algebra test.
#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <dm_motor_bilateral_control/ordinary_k20_research_profile.hpp>
using namespace dm_motor_bilateral_control;
void near(double a,double b) {assert(std::abs(a-b)<1e-12);}

int main() {
  namespace profile = ordinary_k20_research;
  unsigned accepted=0, rejected=0;
  for (double k : {20.,35.,500.,595.,1000.})
  for (double b : {.25,.4,.65,1.5}) for (double d : {0.,.3,.35}) {
    Settings s; s.control_mode=ControlMode::DifferentialTorque;
    s.research_margin_064=true; s.research_cross_velocity_only=true;
    s.stiffness=k; s.local_damping=b; s.coupling_damping=d;
    s.friction_compensation_fraction=0.;
    profile::Shape shape{SpringResponse::range_high(k)/k,
      .5+std::max(0.,k-500.)/500.,0.,.02,1.,.08};
    profile::validate_requested(s,shape,500.,profile::cross_velocity_profile);
    near(native_gains(s).kd,b+d); ++accepted;
    auto reject=[&](const Settings & settings,const char * name) {
      bool failed=false;
      try {profile::validate_requested(settings,shape,500.,name);}
      catch(const std::invalid_argument &) {failed=true;}
      assert(failed); ++rejected;
    };
    // Neither the old selector with new behavior nor a new selector with old
    // behavior is admitted, including D=0 where their numerical gains match.
    reject(s,profile::zero_start_profile);
    s.research_cross_velocity_only=false;
    reject(s,profile::cross_velocity_profile);
    profile::validate_requested(s,shape,500.,profile::zero_start_profile);
    near(native_gains(s).kd,b+2*d); ++accepted;
    assert(profile::zero_start_selected(profile::cross_velocity_profile));
    assert(profile::zero_start_selected(profile::zero_start_profile));
    assert(!profile::zero_start_selected(profile::tunable_profile));
  }
  std::cout<<accepted<<" profile/gain admissions and "<<rejected
    <<" mismatched selector/flag rejections passed\n";
}
