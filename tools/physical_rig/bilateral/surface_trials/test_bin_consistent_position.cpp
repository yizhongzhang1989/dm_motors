#include "bin_consistent_position.hpp"
#include <cassert>
#include <iostream>
#include <limits>
using surface_research::BinConsistentPosition;
template<class F>void rejects(F f){bool bad=false;try{f();}catch(const std::exception&){bad=true;}assert(bad);}
int main(){
 unsigned samples=0;constexpr double bin=BinConsistentPosition::bin;
 for(double origin:{-334.,0.,7.})for(double rate:{-.2,-.02,0.,.02,.2})for(double phase:{.1,.5,.9}){
  BinConsistentPosition f;double time=0.;const double initial=origin+phase*bin;
  double raw0=origin;assert(f.update(time,raw0,rate)==raw0);
  double previous=raw0;
  for(int i=1;i<=2000;++i){
   const double dt=i%3==0?.001:.002;time+=dt;
   const double position=initial+rate*time;
   const double raw=origin+bin*std::floor((position-origin)/bin);
   const double velocity=rate==0?0.:(-50.+(std::floor((rate+50.)*4095./100.)+.5)*100./4095.);
   const double value=f.update(time,raw,velocity);
   assert(std::abs(value-raw)<=bin/2+1e-12);assert(f.update(time,raw,velocity)==value);
   if(rate==0)assert(value==raw0);
   if(rate>0){assert(value>=previous-1e-12);}
   if(rate<0){assert(value<=previous+1e-12);}
   previous=value;++samples;
  }
  f.reset();assert(f.update(0.,raw0,0.)==raw0);
 }
 // One-code alternation stays within the code interval; it is not evidence of
 // physical motion and is not replaced by an invented zero-motion judgement.
 BinConsistentPosition f;assert(f.update(0.,0.,0.)==0.);
 for(int i=1;i<=1000;++i){const double p=(i%2)*bin;const double y=f.update(i*.002,p,0.);assert(std::abs(y-p)<=bin/2+1e-15);}
 f.reset();assert(f.update(1.,0.,0.)==0.);
 rejects([&]{f.update(.9,0.,0.);});rejects([&]{f.update(1.021,0.,0.);});
 rejects([&]{f.update(1.,bin,0.);});rejects([&]{f.update(1.,0.,1.);});
 rejects([&]{f.update(1.001,0.,std::numeric_limits<double>::infinity());});
 rejects([&]{f.update(1.001,std::numeric_limits<double>::max(),0.);});
 assert(f.update(1.,0.,0.)==0.);assert(f.update(1.002,0.,0.)==0.);
 f.reset();rejects([&]{f.update(-1.,0.,0.);});
 std::cout<<samples<<" irregular-time ramp/constant/mirror samples,1000 code alternations,duplicate/reset/error atomicity checks passed\n";
}
