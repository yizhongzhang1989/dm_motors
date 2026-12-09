#include <dm_motor_control/core.hpp>
#include <cassert>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

int main(int argc,char **argv) {
  assert(argc==2);std::ifstream input(argv[1]);assert(input);
  unsigned axis,index,count=0;dm_motor::Command cmd;std::string expected;
  const dm_motor::Mapping mapping{12.5,50.,10.};
  while(input>>axis>>index>>cmd.p>>cmd.v>>cmd.kp>>cmd.kd>>cmd.t>>expected) {
    assert((axis==1 || axis==3) && index<=13000);
    const auto frame=dm_motor::mit_frame(axis,cmd,mapping);
    std::ostringstream hex;hex<<std::hex<<std::setfill('0');
    for(auto byte:frame.data)hex<<std::setw(2)<<unsigned(byte);
    assert(hex.str()==expected);
    const auto decoded=dm_motor::decode_mit(frame,mapping);
    assert(decoded.kd==(axis==1?1.:3.));
    if(axis==3)assert(decoded.kp==0.);
    if(index<=11500 || index>=12700) {
      assert(std::abs(decoded.kd*decoded.v+decoded.t)<1e-12);
    }
    ++count;
  }
  assert(input.eof() && count==26012);
  std::cout<<count<<" full-grid and domain-edge Python/C++ raw-frame matches; decoded baseline cancellation verified\n";
}
