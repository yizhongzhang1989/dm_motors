#include "known_contact_reflection.hpp"
#include <cassert>
#include <cmath>
#include <limits>
#include <iostream>
using surface_research::compressive_master_extra_ff;
template<class F> void rejects(F f) {
  bool caught=false;try {f();}catch(const std::invalid_argument&){caught=true;}assert(caught);
}
int main() {
  size_t cases=0;
  // Both mapped surface normals, all requested representative stiffnesses,
  // the existing contact/free blend, and compressive/tensile/zero error.
  for(int n:{-1,1})for(double k:{20.,200.,1000.})
    for(double w:{0.,.000001,.25,.5,.75,.999999,1.})
      for(double e:{-.1,-.01,-25./65535,0.,25./65535,.01,.1}) {
        double spring=.64*std::tanh(-k*e/.64),old=-(1.-w)*spring;
        double extra=compressive_master_extra_ff(spring,old,w,n);
        if(w==0. || n*spring<=0.)assert(extra==old);
        else assert(extra==-spring);
        const double reflected=w*(spring+extra);
        assert(n*reflected<=1e-16 && std::abs(reflected)<=std::abs(w*(spring+old))+1e-16);
        ++cases;
      }
  rejects([]{compressive_master_extra_ff(.1,0.,.5,1);});
  rejects([]{compressive_master_extra_ff(.1,0.,1.,0);});
  rejects([]{compressive_master_extra_ff(.65,0.,1.,1);});
  rejects([]{compressive_master_extra_ff(.1,0.,-1.,1);});
  rejects([]{compressive_master_extra_ff(.1,0.,1.01,1);});
  rejects([]{compressive_master_extra_ff(std::numeric_limits<double>::quiet_NaN(),0.,1.,1);});
  rejects([]{compressive_master_extra_ff(.1,std::numeric_limits<double>::infinity(),1.,1);});
  rejects([]{compressive_master_extra_ff(.1,0.,std::numeric_limits<double>::quiet_NaN(),1);});
  // The new tensile branch meets the unchanged compressive branch at zero.
  for(int n:{-1,1}) {
    const double eps=1e-12;
    assert(compressive_master_extra_ff(n*eps,0.,1.,n)==-n*eps);
    assert(compressive_master_extra_ff(-n*eps,0.,1.,n)==0.);
  }
  std::cout<<"projection_cases="<<cases<<" invalid_cases=8; kernel only, not controller/hardware qualification\n";
}
