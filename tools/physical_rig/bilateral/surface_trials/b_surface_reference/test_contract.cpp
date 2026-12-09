#include "b_contract.hpp"
#include "governor.hpp"
#include <cassert>
#include <limits>
#include <iostream>
template<class F>void rejects(F f){bool bad=false;try{f();}catch(const std::runtime_error&){bad=true;}assert(bad);}
int main(){using namespace b_positioning;
 entry(lower+.2,-9.5);rejects([]{entry(lower+.1,-9.5);});rejects([]{entry(lower+.31,-9.5);});
 for(int f=1990;f<=2106;++f)target({0,0,0,819.5*5/4095,(f+.5)*20/4095-10});
 rejects([]{target({0,0,0,819.5*5/4095,(2107+.5)*20/4095-10});});
 rejects([]{target({0,0,1,819.5*5/4095,0});});
 physical(lower+.01,.2);rejects([]{physical(lower+.01,.201);});rejects([]{physical(lower-.0501,0);});
 rejects([]{sample(1,.979,0,0,0,1,0,true);});rejects([]{sample(1,.999,.401,0,0,1,0,true);});
 Governor g;bool phases[7]{};double q=lower+.2;
 for(int i=0;i<14999&&!g.complete();++i){double t=i*.002;double vel=0;
  if(t<2){q=lower+.2-.1*t;vel=-.1;}
  else if(t<9)q=lower;
  else{q=lower+.03*(t-9);vel=.03;}
  auto a=g.tick(t,q,vel);target(a);physical(q,vel);phases[g.phase]=true;
 }
 assert(g.complete());for(bool p:phases)assert(p);assert(g.load_started>=1.88&&g.load_started<=2.);assert(g.withdraw_started>=g.load_started+7.);
 Governor stalled;for(int i=0;i<8000;++i)stalled.tick(i*.002,lower+.2,0);rejects([&]{stalled.tick(16,lower+.2,0);});assert(!stalled.complete());
 Governor bad;rejects([&]{bad.tick(0,lower+.2,std::numeric_limits<double>::quiet_NaN());});
 Governor no_exit;for(int i=0;i<6750;++i)no_exit.tick(i*.002,lower,0);rejects([&]{for(int i=6750;i<14500;++i)no_exit.tick(i*.002,lower,0);});assert(!no_exit.complete());
 std::cout<<"surface contract/phase/limits/timeout checks passed\n";
}
