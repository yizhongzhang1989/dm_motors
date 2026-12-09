#include "position_window_velocity24.hpp"
#include <cassert>
#include <iostream>
#include <limits>
using surface_research::PositionWindowVelocity24;
void near(double a,double b,double tol=1e-11){assert(std::abs(a-b)<tol);}
template<class F>void rejects(F f){bool bad=false;try{f();}catch(const std::invalid_argument&){bad=true;}assert(bad);}
int main(){
  unsigned checked=0;
  for(double origin:{-334.,0.,7.})for(double speed:{-.2,-.017,0.,.017,.2}){
    PositionWindowVelocity24 f,mirror;double time=0;
    for(int i=0;i<801;++i){
      if(i)time+=(i%3==0?.003:.002);
      double q=origin+speed*time;
      const double v=f.update(q,time),expected=speed*std::min(time/.024,1.);
      near(v,expected);near(v,-mirror.update(-q,time));near(f.update(q,time),v);++checked;
    }
    auto prior=f;
    rejects([&]{f.update(origin+speed*time+.001,time);});rejects([&]{f.update(std::numeric_limits<double>::quiet_NaN(),time+.002);});
    rejects([&]{f.update(origin,time-.002);});rejects([&]{f.update(origin,time+.021);});
    near(f.update(origin+speed*(time+.002),time+.002),prior.update(origin+speed*(time+.002),time+.002));
    f.reset();near(f.update(100.,50.),0.);
  }
  PositionWindowVelocity24 step;
  for(int i=0;i<=100;++i){const double t=i*.002,q=t>=.04?.003:0.;
    // Linear interpolation at the observed step edges; after 24 ms of a
    // constant position the velocity has no residual state.
    const double v=step.update(q,t);assert(v>=-1e-12&&v<=.003/.024+1e-12);
    if(t>=.064)near(v,0.);
  }
  PositionWindowVelocity24 quantized;
  constexpr double bin=25./65535.;
  for(int i=0;i<=2000;++i){const double t=i*.002;
    const double q=std::floor(.017*t/bin)*bin,v=quantized.update(q,t);
    if(t>=.024)assert(std::abs(v-.017)<=bin/.024+1e-12);
  }
  PositionWindowVelocity24 overflow;overflow.update(-std::numeric_limits<double>::max(),0.);
  rejects([&]{overflow.update(std::numeric_limits<double>::max(),.002);});
  near(overflow.value(),0.);
  std::cout<<checked<<" irregular-time ramp/mirror/duplicate samples; step expiry, quantization bound, invalid-state and reset checks passed\n";
}
