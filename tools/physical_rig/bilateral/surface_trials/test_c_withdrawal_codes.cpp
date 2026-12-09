#include <c_withdrawal_codes.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
template<class F> void rejects(F f) {
  bool caught=false;try{f();}catch(const std::invalid_argument&){caught=true;}assert(caught);
}
int main() {
  const dm_motor::Mapping mapping{12.5,50.,10.};
  const auto neutral=dm_motor::mit_frame(3,{},mapping);
  for(int phase:{-1,0,1}) {
    double impulse=0.;
    for(unsigned n=0;n<51;++n) {
      const auto frame=surface_research::c_withdrawal_frame(neutral,phase,n);
      for(int k=0;k<6;++k)assert(frame.data[k]==neutral.data[k]);
      assert((frame.data[6]&0xf0)==(neutral.data[6]&0xf0));
      const auto decoded=dm_motor::decode_mit(frame,mapping);
      assert(decoded.kp==0 && decoded.kd==0 && std::abs(decoded.t)<=10./4095.+1e-14);
      const int sign=phase==0 ? -1 : (n%2 ? -phase : phase);
      assert(std::abs(decoded.t-sign*10./4095.)<1e-14);
      impulse+=decoded.t*(n<50 ? .002 : .001);
      if(!phase)assert(frame.data==neutral.data);
    }
    const double expected=(phase==0 ? -.101 : phase*.001)*10./4095.;
    assert(std::abs(impulse-expected)<1e-14);
  }
  rejects([&]{surface_research::c_withdrawal_frame(neutral,2,0);});
  auto wrong=neutral;wrong.id=1;rejects([&]{surface_research::c_withdrawal_frame(wrong,1,0);});
  wrong=neutral;wrong.data[7]=0;rejects([&]{surface_research::c_withdrawal_frame(wrong,1,0);});
  wrong=neutral;wrong.length=4;rejects([&]{surface_research::c_withdrawal_frame(wrong,1,0);});
  wrong=neutral;wrong.fd=true;rejects([&]{surface_research::c_withdrawal_frame(wrong,1,0);});
  std::cout<<"Three exact51-frame withdrawal profiles: original parity, opposite-phase signed impulses, metadata and nonneutral rejection passed\n";
}
