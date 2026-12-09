#include "master_displacement_feedforward.hpp"
#include <cassert>
#include <iostream>
#include <limits>

using H=surface_research::MasterDisplacementFeedforward;
static bool close(double a,double b,double tol=1e-12){return std::abs(a-b)<=tol;}
template<class F> void rejects(H& h,F f) {
  const auto old=h.state();const auto t=h.time();bool thrown=false;
  try{f();}catch(const std::invalid_argument&){thrown=true;}
  assert(thrown&&h.time()==t&&h.state().output==old.output&&h.state().target==old.target);
}
int main() {
  int checks=0;
  // Constant ramps have an analytic stationary target; mirror both axes.
  for(int direction:{-1,1})for(double speed:{-.1,-.05,-.02,.02,.05,.1}) {
    H h;H::Step s;
    for(int i=0;i<=1000;++i){s=h.update(i*.002,3.+speed*i*.002,0.,direction);assert(std::abs(s.output)<=H::limit);}
    const double resolved=std::copysign(std::max(0.,std::abs(speed)*H::horizon-H::bin),speed);
    const double expected=direction*H::limit*std::tanh(resolved/H::scale);
    assert(s.history_ready&&close(s.target,expected)&&close(s.output,expected));
    // No new motion: the window target becomes exactly zero; the previous
    // target then decays analytically. No B input can extend this response.
    const double final_position=3.+2.*speed;
    for(int i=1001;i<=1041;++i)s=h.update(i*.002,final_position,0.,direction);
    assert(s.target==0.);const double at=s.filtered;
    for(int i=1042;i<=1110;++i)s=h.update(i*.002,final_position,0.,direction);
    assert(close(s.filtered,at*std::exp(-(.138)/H::tau))&&std::abs(s.output)<.0002);
    h.reset();assert(h.state().output==0.&&h.update(0.,-7.,0.,direction).output==0.);++checks;
  }
  // One-bin stationary code toggles do not produce a target (zero-centered
  // coordinates keep the exact subtraction at the declared arithmetic edge).
  H quiet;for(int i=0;i<1000;++i)assert(quiet.update(i*.002,(i%3)?0.:H::bin,0.,1).output==0.);++checks;
  H h;for(int i=0;i<=200;++i)h.update(i*.002,.1*i*.002,0.,1);
  assert(h.state().output>.09);
  auto partial=h.update(.402,.0402,.25,1);assert(partial.target==0.&&partial.output==.75*partial.filtered&&!partial.history_ready);
  assert(h.update(.404,.0404,1.,1).output==0.);
  assert(h.update(.406,.0406,0.,1).output==0.);
  for(int i=204;i<243;++i){auto s=h.update(i*.002,.1*i*.002,0.,1);assert(!s.history_ready&&s.output==0.);}
  // .486-.080 rounds just below .406 in binary64; require a fully covered
  // interval on the next sample rather than assuming decimal equality.
  assert(h.update(.488,.0488,0.,1).history_ready);++checks;
  const auto same=h.update(.488,.0488,0.,1);assert(same.output==h.state().output);
  rejects(h,[&]{h.update(.488,.0489,0.,1);});
  rejects(h,[&]{h.update(.480,.0486,0.,1);});
  rejects(h,[&]{h.update(.509,.0488,0.,1);});
  rejects(h,[&]{h.update(.490,.0488,0.,-1);});
  for(double bad:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()}) {
    rejects(h,[&]{h.update(bad,.0486,0.,1);});
    rejects(h,[&]{h.update(.490,bad,0.,1);});
    rejects(h,[&]{h.update(.490,.0488,bad,1);});
  }
  rejects(h,[&]{h.update(.490,.0488,-.01,1);});
  rejects(h,[&]{h.update(.490,.0488,1.01,1);});
  rejects(h,[&]{h.update(.490,.0488,0.,0);});checks+=17;
  H full;for(std::size_t i=0;i<H::capacity;++i)full.update(i*1e-6,0.,0.,1);
  rejects(full,[&]{full.update(H::capacity*1e-6,0.,0.,1);});++checks;
  // Causality: changing only the current observation changes the next target,
  // not the already elapsed filter propagation.
  H a,b;for(int i=0;i<=50;++i){a.update(i*.002,0.,0.,1);b.update(i*.002,0.,0.,1);}
  auto sa=a.update(.102,.01,0.,1),sb=b.update(.102,0.,0.,1);
  assert(sa.output==sb.output&&sa.target>sb.target);++checks;
  std::cout<<"master displacement feedforward: "<<checks<<" grouped analytic/state checks passed\n";
}
