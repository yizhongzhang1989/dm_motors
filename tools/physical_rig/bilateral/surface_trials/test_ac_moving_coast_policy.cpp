#include "ac_moving_coast_policy.hpp"
#include <cassert>
#include <iostream>
#include <functional>
using namespace ac_moving_coast;
unsigned checks = 0;
void expect(bool v) {++checks; if (!v) throw std::runtime_error("Policy expectation failed at " + std::to_string(checks));}
void rejected(const std::function<void()> & f) {bool yes=false;try {f();}catch(const std::invalid_argument&){yes=true;}expect(yes);}
void fill(Policy & p, Time now, bool a=true, bool c=true, Time lag=0, bool reverse=false, bool gap=false, bool enabled=true)
{
  for(int j=0;j<=60;++j) {
    if (gap && j>=40 && j<=51) continue;
    auto t=now-120*ms+2*j*ms;
    if(t+lag>now)continue;
    const int progress=j/5;
    if(a)p.observe(1,{t,t+lag,unsigned(20000+(reverse?-progress:progress)),enabled?1u:0u},now);
    if(c)p.observe(3,{t,t+lag,unsigned(50000-progress),enabled?1u:0u},now);
  }
}
int main()
{
  const Time now=first_elapsed;
  {Policy p(0);fill(p,now);auto e=p.evidence(now);expect(e.fresh&&e.moving);expect(e.directed_bins[0][0]==2&&e.directed_bins[1][1]==10);auto d=p.decide(now,true);expect(d.kind==Kind::Moving);expect(p.decide(now+1,true).at==now);}
  {Policy p(0);fill(p,now);expect(p.decide(now,false).kind==Kind::None);expect(p.decide(now,true).kind==Kind::Moving);}
  {Policy p(0);fill(p,now-1);expect(p.decide(now-1,true).kind==Kind::None);}
  for(auto axis:{1,3}) {Policy p(0);fill(p,now,axis==1,axis==3);expect(!p.evidence(now).moving);expect(p.decide(now,true).kind==Kind::None);}
  {Policy p(0);fill(p,now,true,true,0,true);expect(p.evidence(now).directed_bins[0][1]<0);expect(p.decide(now,true).kind==Kind::None);}
  {Policy p(0);fill(p,now,true,true,0,false,true);expect(!p.evidence(now).moving);}
  {Policy p(0);fill(p,now,true,true,0,false,false,false);expect(!p.evidence(now).fresh);expect(p.decide(now,true).kind==Kind::None);}
  {Policy p(0);fill(p,now);expect(!p.evidence(now+20*ms).fresh);}
  {Policy p(0);fill(p,now,true,true,18*ms);auto e=p.evidence(now);expect(e.fresh);expect(e.counts[0][0]==2);expect(!e.moving);}
  {Policy p(0);fill(p,now,true,true,20*ms);expect(!p.evidence(now).fresh);}
  {Policy p(0);for(int j=0;j<51;++j){auto t=last_elapsed-100*ms+j*2*ms; p.observe(1,{t,t,20000,1},t);p.observe(3,{t,t,50000,1},t);}auto d=p.decide(last_elapsed,true);expect(d.kind==Kind::Fallback);expect(!d.evidence.moving);}
  {Policy p(0);fill(p,last_elapsed);expect(p.decide(last_elapsed,true).kind==Kind::Moving);}
  {Policy p(0);fill(p,last_elapsed+1);rejected([&]{p.decide(last_elapsed+1,true);});}
  {Policy p(0);p.decide(10,true);rejected([&]{p.decide(9,true);});}
  {Policy p(0);rejected([&]{p.observe(2,{1,1,1,1},1);});rejected([&]{p.observe(1,{2,1,1,1},2);});rejected([&]{p.observe(1,{1,2,1,1},1);});rejected([&]{p.observe(1,{1,1,65536,1},1);});rejected([&]{p.observe(1,{1,1,1,2},1);});p.observe(1,{1,2,1,1},2);rejected([&]{p.observe(1,{1,3,1,1},3);});rejected([&]{p.observe(1,{0,3,1,1},3);});}
  // Net direction, not unsigned span: out-and-back cannot produce a witness.
  {Policy p(0);for(int j=0;j<=50;++j){auto t=now-100*ms+2*j*ms;int n=j<=25?j:50-j;p.observe(1,{t,t,unsigned(20000+n),1},t);p.observe(3,{t,t,unsigned(50000-n),1},t);}expect(!p.evidence(now).moving);expect(p.evidence(now).directed_bins[0][1]==0);}
  std::cout << "policy_checks=" << checks << " passed\n";
}
