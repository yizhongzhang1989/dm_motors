#include "native_mit_adaptive.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace native_mit_adaptive;
int main() {
  Policy p(0);int began=-1;double at=0,initial=0;
  const auto quantize=[](double x){return std::floor((x+12.5)/bin)*bin-12.5;};
  for(int tick=0;tick<1000;++tick) {
    const double now=began<0?tick*.002:at+(tick-began)*.002-.0001;
    const double acquired=std::max(0.,now-.001);
    const double q=.06*std::max(0.,acquired-.06);
    p.observe({acquired,quantize(q),quantize(-q),q>0?.06:0.,q>0?-.06:0.});
    const auto d=p.at(tick,now);
    if(began<0&&d.phase==Withdraw){began=tick;at=now;initial=d.force;}
    else if(began>=0) {
      const int elapsed=tick-began;
      if(elapsed<=3) {
        const double wanted=initial*(1-elapsed/3.);
        if(std::abs(d.force-wanted)>1e-12)throw std::runtime_error("Native ramp depends on wall-clock jitter");
        if(elapsed==3) {
          if(d.phase!=Recover||d.force!=0)throw std::runtime_error("Third native interval did not finish release");
          std::cout<<"Three-interval native ramp finishes under100us early final decision\n";return 0;
        }
      }
    }
  }
  throw std::runtime_error("Prescribed moving pair never reached withdrawal");
}
