#include "native_mit_adaptive.hpp"
#include <cassert>
#include <iostream>
using namespace native_mit_adaptive;
int main(){
 for(int observed_phase=0;observed_phase<5;++observed_phase){
  Policy p(1.);int entered=-1;
  for(int tick=0;tick<45;++tick){double t=1.+tick*.002;double cq=tick>=35+observed_phase?-2*bin:0;
   p.observe({t,0,cq,0,0});auto d=p.at(tick,t);
   if(tick==35+observed_phase&&observed_phase<2){assert(d.phase==Pulse);assert(std::abs(d.force-(observed_phase==0?.04:.012))<1e-10);}
   if(d.phase==Track&&entered<0)entered=tick;
  }
  assert(entered==35+std::max(2,observed_phase));
 }
 std::cout<<"5 acquired-motion source-phase handoffs passed\n";
}
