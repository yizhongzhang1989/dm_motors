#include "encoder_lag_assist.hpp"
#include <cassert>
#include <iostream>
#include <limits>
using surface_research::EncoderLagAssist;
void near(double a,double b){assert(std::abs(a-b)<1e-12);}
template<class F>void rejects(F f){bool bad=false;try{f();}catch(const std::invalid_argument&){bad=true;}assert(bad);}
int main(){
  // No A progress: encoder differences cannot create their own permission.
  EncoderLagAssist no_master,quiet;
  for(int i=0;i<=2500;++i){double t=i*.002;
    near(no_master.update(t,0.,.02*std::sin(7*t),1)[1],0.);
    near(quiet.update(t,.02*t,.00075*std::sin(90*t),1)[1],0.);
  }
  assert(no_master.events()==0);assert(quiet.events()>0);
  // Mirroring and reversed coordinate direction preserve the permission sign
  // and bound, without transferring a force to A.
  EncoderLagAssist a,mirror,direction;double last=0.;unsigned checked=0;
  for(int i=0;i<=3000;++i){double t=i*.002;
    double q=t<2?.025*t:t<4?.025*(4-t):0.;
    double d=t<2?-.008*t:t<4?.008*(t-4):0.;
    const auto x=a.update(t,q,d,1),y=mirror.update(t,-q,-d,1),v=direction.update(t,q,-d,-1);
    near(x[0],0.);near(x[1],-y[1]);near(x[1],-v[1]);
    assert(std::abs(x[1])<=std::abs(a.permission())+1e-15);
    assert(x[1]*a.permission()>=0);assert(std::abs(x[1])<=.06);
    assert(std::abs(x[1]-last)<=4*.002+1e-12);last=x[1];++checked;
    if(i==800)assert(x[1]>.015);
    if(i==1800)assert(x[1]<-.015);
  }
  assert(std::abs(a.output())<1e-12);
  // Constant difference eventually gives zero even with continuing A progress.
  EncoderLagAssist dc;double largest=0.;
  for(int i=0;i<=2500;++i){double t=i*.002;double d=t<.2?0.:-.008;
    auto x=dc.update(t,.02*t,d,1);largest=std::max(largest,std::abs(x[1]));
  }
  assert(largest>.02);assert(dc.events()>20);assert(std::abs(dc.output())<1e-12);
  // Changed duplicates, nonfinite values, stale data and direction changes
  // cannot partly advance the permission or the new filter.
  EncoderLagAssist bad;bad.update(10.,1.,.004,1);bad.update(10.01,1.003,0.,1);
  const auto before=bad;
  rejects([&]{bad.update(10.01,1.004,0.,1);});
  rejects([&]{bad.update(10.01,1.003,.001,1);});
  rejects([&]{bad.update(10.,1.003,0.,1);});
  rejects([&]{bad.update(10.031,1.003,0.,1);});
  rejects([&]{bad.update(10.02,1.003,0.,-1);});
  rejects([&]{bad.update(10.02,1.003,std::numeric_limits<double>::quiet_NaN(),1);});
  near(bad.output(),before.output());assert(bad.events()==before.events());
  auto expected=before;near(bad.update(10.02,1.003,0.,1)[1],expected.update(10.02,1.003,0.,1)[1]);
  const auto duplicate=bad;near(bad.update(10.02,1.003,0.,1)[1],duplicate.output());
  bad.reset();near(bad.update(100.,7.,-.02,-1)[1],0.);assert(bad.events()==0);
  std::cout<<checked<<" bounded mirrored samples plus no-master, quantization-jitter, DC-decay, expiry, invalid-before-mutation and reset checks passed\n";
}
