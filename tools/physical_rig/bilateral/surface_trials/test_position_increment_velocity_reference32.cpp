#include "position_increment_velocity_reference32.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using Reference=surface_research::PositionIncrementVelocityReference32;
void near(double a,double b,double tolerance=1e-8){assert(std::abs(a-b)<tolerance);}
template<class F> void rejects(F f){bool caught=false;try{f();}catch(const std::exception&){caught=true;}assert(caught);}
int main(){
  // Exact linear motion despite irregular sample times and large coordinate offset.
  for(double direction:{-1.,1.}){
    Reference a,b;double t=1.;near(a.update(0.,t),0.);near(b.update(-329.,t),0.);
    for(int i=1;i<=200;++i){t+=(i%3+1)*.001;const double q=direction*.02*(t-1.);near(a.update(q,t),direction*.02);near(b.update(q-329.,t),a.value());}
  }
  // The chosen time window, rather than a fixed sample count, determines reversal/stop.
  Reference a;double q=0.;a.update(q,0.);
  for(int i=1;i<=32;++i){q=i*.002*.02;a.update(q,i*.002);}near(a.value(),.02);
  for(int i=1;i<=16;++i){q-=.002*.02;near(a.update(q,.064+i*.002),.02*(1.-2.*i/16.));}
  for(int i=1;i<=16;++i)near(a.update(q,.096+i*.002),-.02*(1.-i/16.));
  // Already-received irregular bracketing points interpolate the trailing edge.
  Reference b;b.update(0.,1.);b.update(.0001,1.010);b.update(.0004,1.023);
  near(b.update(.0008,1.039),(.0008-.00007)/.032);
  // Rejected input and copied speculative state do not mutate committed history.
  const double v=b.value();near(b.update(.0008,1.039),v);
  rejects([&]{b.update(.0009,1.039);});rejects([&]{b.update(.0008,1.038);});
  rejects([&]{b.update(.001,1.070);});rejects([&]{b.update(std::numeric_limits<double>::quiet_NaN(),1.040);});near(b.value(),v);
  auto pending=b;pending.update(.001,1.041);near(b.value(),v);
  b.reset();near(b.update(400.,2.),0.);near(b.update(400.,2.002),0.);
  // Bounded storage rejection is transactional, not an unchecked overwrite.
  Reference c;c.update(0.,0.);for(int i=1;i<128;++i)c.update(i*.00001,i*.0001);
  const double old=c.value();rejects([&]{c.update(.002,.0128);});near(c.value(),old);
  std::cout<<"{\"passed\":true,\"groups\":5,\"hardware_admission\":false}\n";
}
