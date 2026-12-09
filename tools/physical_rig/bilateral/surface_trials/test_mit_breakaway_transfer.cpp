#include "mit_breakaway_policy.hpp"
#include <iostream>
using namespace mit_breakaway;
double quantize(double x) {return std::floor((x+12.5)/bin)*bin-12.5;}
int main() {try {
  for(double av : {0.,3*100./4095.,-2*100./4095.}) {
    Policy policy(0);double previous=0;bool crossed=false;
    const double a0=quantize(0);
    for(int i=0;i<200;++i) {
      const double t=i*.002;
      const double aq=quantize(.04*std::max(0.,t-.17));
      policy.observe({t,aq,quantize(-.04*t),av,0});
      const auto d=policy.at(i,t);
      if(!crossed && aq-a0>=bin) {
        if(std::abs(d.force-previous)>.001)throw std::runtime_error("Force discontinuity at A damping split");
        crossed=true;
      }
      if(d.force<0 || d.force>.65)throw std::runtime_error("Unbounded force during split");
      previous=d.force;
    }
    if(!crossed)throw std::runtime_error("Test did not cross coupling observation");
  }
  std::cout<<"{\"transfer_cases\":3,\"passed\":true}\n";
  return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
