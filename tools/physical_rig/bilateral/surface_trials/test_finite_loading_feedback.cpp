#include "finite_loading_feedback.hpp"
#include <cassert>
#include <iostream>
#include <limits>
using F = surface_research::FiniteLoadingFeedback;
int main() {
  F x; auto r=x.update(0.,0.,.002,0.,0.); assert(r.correction==0. && r.codes==0);
  for(int i=1;i<=50;++i) r=x.update(i*.002,i*.002,.002,0.,0.);
  const double expected=F::gain*(.002-F::bin)*.1;
  assert(std::abs(r.correction-expected)<1e-15 && r.codes==1);
  auto last=r;
  // The newly received reversal cannot alter the preceding interval's rate.
  r=x.update(.102,.102,-.02,0.,0.);
  assert(r.preceding_rate==last.preceding_rate && r.correction>last.correction);
  r=x.update(.104,.104,-.02,0.,0.); assert(r.preceding_rate==-F::rate_limit);
  x.reset(); F mirror;
  for(int i=0;i<=2000;++i) {
    r=x.update(i*.002,i*.002,.03,0.,0.);
    auto n=mirror.update(i*.002,i*.002,-.03,0.,0.);
    assert(r.codes==-n.codes && r.correction==-n.correction);
  }
  assert(r.codes==40 && r.correction==40*F::bin);
  const auto duplicate=x.update(4.,4.,.03,0.,0.); assert(duplicate.correction==r.correction);
  const auto check_reject=[&](double t,double st,double p,double o,double ref) {
    bool rejected=false;try{x.update(t,st,p,o,ref);}catch(const std::invalid_argument&){rejected=true;}
    assert(rejected); auto same=x.update(4.,4.,.03,0.,0.);assert(same.correction==r.correction);
  };
  check_reject(4.1,4.1,.03,0.,0.);check_reject(4.002,4.003,.03,0.,0.);
  check_reject(4.002,3.9,.03,0.,0.);check_reject(4.002,4.,.04,0.,0.);
  check_reject(4.002,4.002,.03,1.,0.);check_reject(3.998,3.998,.03,0.,0.);
  check_reject(4.002,4.002,std::numeric_limits<double>::quiet_NaN(),0.,0.);
  x.reset();for(int i=0;i<13000;++i)r=x.update(i*.002,i*.002,0.,0.,0.);
  bool expired=false;try{x.update(26.,26.,0.,0.,0.);}catch(const std::invalid_argument&){expired=true;}
  assert(expired);x.reset();r=x.update(27.,27.,F::bin/2,0.,0.);assert(r.codes==0);
  r=x.update(27.002,27.002,F::bin/2,0.,0.);assert(r.correction==0.);
  std::cout<<"Finite loading: analytic integration, causality, bounds, mirror, expiry, reset and invalid-state checks passed\n";
}
