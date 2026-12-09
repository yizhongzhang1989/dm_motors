#include "withdrawal_source_contract.hpp"
#include <iostream>
#include <random>
using namespace surface_research;
int main() {
  std::mt19937_64 random(1116);
  unsigned long cases=0,old_misses=0;
  for(int trial=0;trial<100;++trial) {
    const double go=trial==0 ? 4155713.1190080764 :
      (random()%1000000000)+double(random()%1000000000)*1e-9;
    for(int i=1;i<=13000;++i) {
      const double tick=go+i/500.;
      const double before=std::nextafter(tick,-INFINITY),after=std::nextafter(tick,INFINITY);
      if(withdrawal_plan_index(go,before)!=i-1 || withdrawal_plan_index(go,tick)!=i ||
         withdrawal_plan_index(go,after)!=i)throw std::runtime_error("Absolute grid selection failed");
      // The exact operation in the old source was upper_bound(relative knots,
      // tick-go); record how often the intended tick falls below its own knot.
      if(tick-go<i/500.)++old_misses;
      cases+=3;
    }
  }
  if(!old_misses || withdrawal_plan_index(100,99)!=-1 ||
     withdrawal_plan_index(100,126)!=13000 || withdrawal_plan_index(100,127)!=13000)
    throw std::runtime_error("Source clock endpoint/baseline check failed");
  for(double invalid:{NAN,INFINITY,-INFINITY}) {
    bool rejected=false;
    try{(void)withdrawal_plan_index(1,invalid);}catch(const std::exception&){rejected=true;}
    if(!rejected)throw std::runtime_error("Invalid clock accepted");
  }
  std::cout<<"{\"boundary_checks\":"<<cases<<",\"old_exact_tick_misselections\":"<<old_misses
           <<",\"new_misselections\":0}\n";
}
