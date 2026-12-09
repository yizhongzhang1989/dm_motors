#include "finite_supervision.hpp"
#include <cassert>
#include <iostream>
using can_bus::FiniteSupervision;
constexpr uint64_t ms=1000000, t=1000*ms;
void renew(FiniteSupervision & s, uint64_t n, uint64_t at) {
  assert(s.heartbeat(0,77,n,at,at)); assert(s.heartbeat(1,77,n,at,at));
}
int main() {
  {FiniteSupervision s(77,0,0); assert(s.ready(t));s.activate(t);assert(!s.expired(t+1000000*ms));}
  {FiniteSupervision s(77,20,100);assert(!s.ready(t));
   assert(s.heartbeat(0,77,1,t,t));assert(!s.ready(t));
   assert(s.heartbeat(1,77,1,t,t));assert(s.ready(t));s.activate(t);
   assert(!s.expired(t+20*ms-1));assert(s.expired(t+20*ms));
   assert(!s.heartbeat(0,77,2,t+20*ms,t+20*ms));assert(!s.ready(t+20*ms));}
  {FiniteSupervision s(77,20,100);renew(s,1,t);s.activate(t);
   assert(s.heartbeat(0,77,2,t+10*ms,t+10*ms));assert(s.expired(t+20*ms));
   assert(s.reason()=="independent monitor heartbeat expired");}
  {FiniteSupervision s(77,20,100);renew(s,1,t);s.activate(t);
   assert(s.heartbeat(1,77,2,t+10*ms,t+10*ms));assert(s.expired(t+20*ms));
   assert(s.reason()=="control owner heartbeat expired");}
  {FiniteSupervision s(77,20,100);renew(s,1,t);s.activate(t);
   for(int j=1;j<10;++j){renew(s,j+1,t+j*10*ms);s.activate(t+j*10*ms);}
   assert(s.started()==t);assert(!s.expired(t+100*ms-1));assert(s.expired(t+100*ms));
   assert(s.reason()=="finite supervision duration expired");}
  {FiniteSupervision s(77,20,100);renew(s,5,t);
   assert(!s.heartbeat(0,78,6,t+ms,t+ms));assert(!s.heartbeat(0,77,5,t+ms,t+ms));
   assert(!s.heartbeat(0,77,6,t,t+ms));assert(!s.heartbeat(0,77,6,t+2*ms,t+ms));
   assert(!s.heartbeat(0,77,6,t+ms,t+21*ms));assert(!s.heartbeat(2,77,6,t+ms,t+ms));
   assert(!s.heartbeat(0,77,0,t+ms,t+ms));assert(!s.ready(t+20*ms));}
  {FiniteSupervision s(77,20,100);renew(s,1,t);s.activate(t);
   assert(!s.heartbeat(0,77,2,t+21*ms,t+21*ms));assert(s.expired(t+21*ms));}
  {FiniteSupervision s(77,20,100);renew(s,1,t);s.activate(t);assert(s.expired(t-1));}
  {FiniteSupervision s(77,20,100);renew(s,1,t);assert(!s.expired(t+10000*ms));
   renew(s,2,t+10000*ms);s.activate(t+10000*ms);assert(s.started()==t+10000*ms);}
  for(auto args:{std::pair<int,int>{-1,100},{1,100},{101,100},{20,99},{20,60001}}) {
    bool threw=false;try{FiniteSupervision s(77,args.first,args.second);}catch(const std::invalid_argument&){threw=true;}
    assert(threw);
  }
  std::cout<<"9 temporal scenarios and 5 invalid configurations passed\n";
}
