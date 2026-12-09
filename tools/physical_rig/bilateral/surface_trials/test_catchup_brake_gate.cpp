#include "catchup_brake_gate.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

int main() {
  using surface_research::catchup_brake_weight;
  const double h=25./65535.;
  unsigned cases=0;
  for (int dir : {-1,1}) for (double v : {-.2,.2}) {
    const double sign=v>0?1.:-1.;
    for (double error : {-10*h,-2*h,-1.5*h,-h,0.,h,1.5*h,2*h,10*h}) {
      const double g=catchup_brake_weight(error,v,dir,0.,h);
      assert(g>=0 && g<=1);
      assert(g==catchup_brake_weight(-error,-v,dir,0.,h));
      assert(g==catchup_brake_weight(-error,v,-dir,0.,h));
      if (dir*error*sign>=-h) assert(g==0.);
      if (dir*error*sign<=-2*h) assert(g==1.);
      assert(catchup_brake_weight(error,v,dir,1.,h)==1.);
      assert(std::abs(catchup_brake_weight(error,v,dir,.3,h)-(.3+.7*g))<1e-15);
      const double old=-sign*.1,now=old*g;
      assert(now*v<=0. && std::abs(now)<=std::abs(old));
      ++cases;
    }
    assert(std::abs(catchup_brake_weight(-sign*dir*1.5*h,v,dir,0.,h)-.5)<1e-15);
  }
  assert(catchup_brake_weight(100.,0.,1,0.,h)==0.);
  unsigned rejected=0;
  const auto rejects=[&](double e,double v,int d,double w,double bin){
    try { (void)catchup_brake_weight(e,v,d,w,bin); }
    catch (const std::invalid_argument&) { ++rejected;return; }
    assert(false);
  };
  const double nan=std::numeric_limits<double>::quiet_NaN();
  rejects(nan,0,1,0,h);rejects(0,nan,1,0,h);rejects(0,0,0,0,h);
  rejects(0,0,1,-.1,h);rejects(0,0,1,1.1,h);rejects(0,0,1,nan,h);
  rejects(0,0,1,0,0);rejects(0,0,1,0,nan);
  std::cout<<cases<<" sign/contact/brake cases; "<<rejected<<" invalid cases\n";
}
