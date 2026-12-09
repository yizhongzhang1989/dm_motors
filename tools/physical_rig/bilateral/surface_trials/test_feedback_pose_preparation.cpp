#include "feedback_pose_preparation.hpp"
#include <functional>
#include <iostream>
namespace p=surface_research::feedback_pose;
unsigned checks=0;
void check(bool b){++checks;if(!b)throw std::runtime_error("pose check "+std::to_string(checks));}
void reject(const std::function<void()>& f){bool hit=false;try{f();}catch(const std::exception&){hit=true;}check(hit);}
constexpr uint64_t origin_ns=100000000000ULL;
p::Sample sample(unsigned code,unsigned status,uint64_t ns,double velocity=0) {return {ns,code,status,25,25,velocity};}
void observe(p::Observation& o,unsigned a,unsigned c,uint64_t ns){o.a.observe(sample(a,0,ns));o.c.observe(sample(c,1,ns));}
double t(unsigned i){return (origin_ns+i*2000000ULL)*1e-9;}
int main(){
  const double a=p::native(45000),c=p::native(51000);p::Observation obs;observe(obs,45000,51020,origin_ns);
  p::Controller control(t(0),a,c,obs,p::center(51020));
  auto proposal=control.propose(t(0),obs);check(!proposal.done&&proposal.p_code==82&&proposal.d_code==2457);control.commit(proposal);
  reject([&]{control.commit(proposal);});
  auto original=control.state();observe(obs,45000,51020,origin_ns+2000000);
  auto pending=control.propose(t(1),obs);check(control.state().revision==original.revision);check(pending.next.residual<0);
  // A discarded publication cannot consume an increment. A later candidate
  // starts at the last committed time and catches up within the same limit.
  observe(obs,45000,51020,origin_ns+4000000);auto later=control.propose(t(2),obs);
  check(later.next.residual<pending.next.residual);control.commit(later);
  for(unsigned i=3;i<=100;++i){observe(obs,45000,51020,origin_ns+i*2000000ULL);auto v=control.propose(t(i),obs);control.commit(v);}
  check(control.state().reference<p::center(51020)-2*p::bin); // Sub-code increments must move.
  check(std::abs(control.state().residual)<=.5*p::bin+1e-12);
  reject([&]{control.propose(t(104),obs);});
  reject([&]{auto h=obs.a;h.observe(sample(45000,1,origin_ns+202000000));});
  reject([&]{auto h=obs.a;h.observe(sample(45000,0,origin_ns+200000000));});
  reject([&]{auto h=obs.c;auto s=sample(51020,1,origin_ns+202000000);s.mos=48;h.observe(s);});
  reject([&]{auto h=obs.c;h.observe(sample(51020,1,origin_ns+202000000,.5001));});
  reject([&]{auto h=obs.c;h.observe(sample(51020,1,origin_ns+202000000,std::numeric_limits<double>::quiet_NaN()));});
  reject([&]{p::Controller bad(t(105),a,c,obs,p::center(51020));});
  reject([&]{p::Controller bad(t(100),a,c-.1,obs,p::center(51020));});
  reject([&]{p::Controller bad(t(100),a,c,obs,p::center(51000));});
  // Completion needs the entire two-axis raw window, not only its endpoints.
  p::Observation settled;observe(settled,45000,51000,origin_ns);p::Controller good(t(0),a,c,settled,p::center(51000));
  bool began=false,done=false;double release=0;
  for(unsigned i=0;i<=760;++i){
    if(i)observe(settled,45000,51000,origin_ns+i*2000000ULL);
    const auto v=good.propose(t(i),settled);
    if(v.next.phase==p::Phase::Unload&&!began){began=true;release=v.next.unload_start+1;check(v.next.unload_start>=t(250));}
    if(v.done){check(t(i)>=release);good.commit(v);done=true;break;}
    check(v.bound<=.65);good.commit(v);
  }
  check(began&&done);reject([&]{good.propose(release+.002,settled);});
  p::Observation spike;observe(spike,45000,51000,origin_ns);
  for(unsigned i=1;i<=250;++i)observe(spike,i==200?45004:45000,51000,origin_ns+i*2000000ULL);
  check(!spike.a.settled(t(250),t(0),a,0));check(spike.c.settled(t(250),t(0),c,1));
  p::Observation no_a;no_a.c.observe(sample(51000,1,origin_ns));reject([&]{p::Controller bad(t(0),a,c,no_a,p::center(51000));});
  // Persistent offset cannot be awarded arrival by extending the seek clock.
  p::Observation offset;observe(offset,45000,51020,origin_ns);p::Controller timeout(t(0),a,c,offset,p::center(51020));
  bool failed=false;std::string reason;
  for(unsigned i=0;i<=3000;++i){
    if(i)observe(offset,45000,51020,origin_ns+i*2000000ULL);
    try{auto v=timeout.propose(t(i),offset);timeout.commit(v);}
    catch(const std::exception& e){failed=true;reason=e.what();break;}
  }
  check(failed&&reason=="pose seek deadline");
  check(std::abs(timeout.state().reference-c)<=p::reference_limit);
  p::Observation moving;observe(moving,45000,51000,origin_ns);p::Controller limited(t(0),a,c,moving,p::center(51000));
  observe(moving,45000,51053,origin_ns+2000000);reject([&]{limited.propose(t(1),moving);});
  p::Observation fresh;observe(fresh,45000,51000,origin_ns);p::Controller old(t(0),a,c,fresh,p::center(51000));
  reject([&]{old.propose(t(0)+.0061,fresh);});
  std::cout<<checks<<" feedback pose state/guard checks passed\n";
}
