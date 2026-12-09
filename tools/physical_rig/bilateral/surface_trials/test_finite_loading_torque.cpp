#include "finite_loading_torque.hpp"
#include <cassert>
#include <iostream>
#include <limits>
using F=surface_research::FiniteLoadingTorque;
int main(){
  // Recover the original FF code exactly when the native spring has zero
  // extension, including asymmetric floor quantization around zero.
  for(int code=1966;code<=2128;++code) {
    const double base=(code+.5)*20./4095.-10.;
    if(std::abs(base)>.4)continue;
    const int p=57610;const double q=p*25./65535.-12.5;
    const auto r=F::convert(p,q,base);
    assert(r.feedforward_code==code && !r.saturated);
    assert(int((r.requested_torque+10.)*4095./20.)==r.feedforward_code);
  }
  // Dense reachable and deliberately large position errors. For each encoded
  // command, both endpoints bound the affine damping effort for the entire
  // allowed velocity interval. No acceleration or position-age assumption.
  bool lower=false,upper=false;double worst=0.;
  for(int i=-2000;i<=2000;++i)for(double base:{-.4,0.,.4}) {
    const int p=57610;const double q=p*25./65535.-12.5+i*.001;
    const auto r=F::convert(p,q,base);
    assert(int((r.requested_torque+10.)*4095./20.)==r.feedforward_code);
    for(double v:{-.5,0.,.5}) {
      const double force=F::kd*(F::velocity-v)+r.encoded_torque;
      assert(std::abs(force)<=.8+1e-12);worst=std::max(worst,std::abs(force));
    }
    if(!r.saturated)assert(std::abs(r.encoded_torque-r.desired_torque)<=F::torque_bin/2+1e-12);
    lower|=r.saturated && r.desired_torque<0;upper|=r.saturated && r.desired_torque>0;
  }
  assert(lower && upper && worst>.79);
  // MIT coordinate endpoints remain bounded despite a huge host spring error.
  for(int p:{0,65535})for(double q:{-12.5,12.5})assert(F::convert(p,q,.4).velocity_envelope<=.8);
  for(double bad:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity(),13.}) {
    bool rejected=false;try{F::convert(57610,bad,0);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
  }
  for(int p:{-1,65536}){bool rejected=false;try{F::convert(p,9,0);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);}
  bool rejected=false;try{F::convert(57610,9,.401);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
  std::cout<<"Finite loading native P0 torque conversion: codec, matched-position equivalence, velocity envelope, saturation, invalid inputs passed; peak="<<worst<<'\n';
}
