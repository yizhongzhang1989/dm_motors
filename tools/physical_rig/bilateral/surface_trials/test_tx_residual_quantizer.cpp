#include <tx_residual_quantizer.hpp>
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <cassert>
#include <iostream>
#include <limits>
using Q=surface_research::TxResidualQuantizer;
void near(double a,double b,double e=1e-12) {assert(std::abs(a-b)<e);}
template<class F> void rejects(F f) {
  bool caught=false;try {f();} catch (const std::invalid_argument&) {caught=true;}assert(caught);
}
int main() {
  const double kd=655.*5/4095.;
  const double velocity=-50.+2047.*100/4095.;
  const double request=-kd*velocity;
  Q q;double integral=0.,previous_error=0.;unsigned low=0,high=0;
  // Known constant desired zero native offset: arithmetic sum checked against
  // the complete actual MIT decoder, not a second copy of the selection rule.
  for(int n=0;n<10000;++n) {
    const double t=n*.002;
    if(n)integral+=previous_error*.002;
    auto p=q.propose(t,request);near(p.residual_before,integral,1e-11);
    assert(p.code==2049 || p.code==2050);low+=p.code==2049;high+=p.code==2050;
    auto frame=dm_motor::mit_frame(1,{0,0,0,.8,request},{12.5,50.,10.});
    const auto before=frame;
    frame.data[6]=(frame.data[6]&0xf0)|unsigned(p.code>>8);
    frame.data[7]=unsigned(p.code&255);
    for(int k=0;k<6;++k)assert(frame.data[k]==before.data[k]);
    assert((frame.data[6]&0xf0)==(before.data[6]&0xf0));
    auto decoded=dm_motor::decode_mit(frame,{12.5,50.,10.});
    near(decoded.t,p.decoded);near(decoded.kd,kd);near(decoded.v,velocity);
    previous_error=-(decoded.kd*decoded.v+decoded.t);
    near(previous_error,request-p.decoded);
    q.commit(p);
    assert(std::abs(integral+previous_error*.002)<=Q::step*.001+1e-11);
  }
  const double residual=q.withdraw(20.);integral+=previous_error*.002;
  near(residual,integral,1e-11);assert(!q.active());assert(low>4900 && high>4900);
  assert(std::abs(residual/20.)<Q::step*.001/20.+1e-12);
  auto stale=q.propose(21.,.01);q.withdraw(21.);rejects([&]{q.commit(stale);});

  // Variable real holds and abandoned proposals. A skipped send must preserve
  // the old request/encoding until the next successful send, never replay it.
  double time=30.,area=0.,old_request=0.,old_decoded=0.;bool have=false;
  unsigned skipped=0;
  for(int n=0;n<4000;++n) {
    const double dt=(n%4==0 ? .006 : n%4==1 ? .001 : n%4==2 ? .003 : .002);
    time+=dt;
    if(have)area+=(old_request-old_decoded)*dt;
    const double ff=.15*std::sin(n*.031)+.008*std::cos(n*.13);
    auto p=q.propose(time,ff);
    near(p.residual_before,area,1e-10);
    assert(std::abs(p.decoded-ff)<=Q::step+1e-12);
    if(n%7==3) {++skipped;continue;}
    q.commit(p);old_request=ff;old_decoded=p.decoded;have=true;
    rejects([&]{q.commit(p);});
  }
  near(q.withdraw(time+.004),area+(old_request-old_decoded)*.004,1e-10);
  assert(skipped>500);
  auto p=q.propose(100.,0.);q.commit(p);const auto generation=q.generation();
  rejects([&]{q.propose(100.,.1);});rejects([&]{q.propose(99.,.1);});
  rejects([&]{q.propose(100.021,.1);});rejects([&]{q.propose(100.002,NAN);});
  rejects([&]{q.propose(100.002,10.01);});rejects([&]{q.withdraw(99.);});
  assert(q.generation()==generation);
  auto altered=q.propose(100.002,.01);++altered.code;rejects([&]{q.commit(altered);});
  assert(q.generation()==generation);q.withdraw(100.002);
  for(double ff:{-10.,10.,0.,-.8,.8}) {
    auto b=q.propose(200.,ff);assert(b.code>=0 && b.code<=4095);
    q.commit(b);q.withdraw(200.002);
  }
  std::cout<<"10000 exact zero-offset native frames; 4000 variable holds with skipped sends; "
    <<"stale/duplicate/tampered/invalid rejection and STOP debt discard passed\n";
}
