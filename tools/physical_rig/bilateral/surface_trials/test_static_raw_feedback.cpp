#include "static_raw_feedback.hpp"
#include <cassert>
#include <cmath>
#include <vector>

struct Frame {
  unsigned can_id{}, channel{}, length{8};
  bool extended{}, rtr{}, error{}, fd{}, brs{};
  uint64_t received_steady{10000000000ULL};
  std::vector<uint8_t> data{0x13,0xf7,0x7b,0x7f,0xf8,0x00,28,26};
};

int main() {
  Frame frame;
  auto sample = surface_research::static_raw_feedback(frame);
  assert(sample && sample->received_ns == frame.received_steady);
  assert(sample->receive_time == 10. && sample->status == 1);
  assert(sample->native_position == 63355*25./65535.-12.5);
  assert(sample->velocity == 2047*100./4095.-50.);
  assert(sample->torque == 2048*20./4095.-10.);
  assert(sample->mos_temperature == 28 && sample->rotor_temperature == 26);
  assert(surface_research::static_raw_hex(*sample) == "13f77b7ff8001c1a");
  for (unsigned op : {0x33,0x55,0xaa}) {
    Frame read;read.data={3,0,uint8_t(op),81,1,2,3,4};
    assert(!surface_research::static_raw_feedback(read));
  }
  // Exhaust every native position code and representative signed V/T codes.
  for (unsigned p=0;p<65536;++p) {
    Frame f;f.data[1]=p>>8;f.data[2]=p&255;
    const auto value=surface_research::static_raw_feedback(f);
    assert(value && value->native_position==p*25./65535.-12.5);
  }
  for (unsigned code : {0,1,2047,2048,4094,4095}) {
    Frame f;f.data[3]=code>>4;f.data[4]=((code&15)<<4)|(code>>8);f.data[5]=code&255;
    const auto value=surface_research::static_raw_feedback(f);
    assert(value && value->velocity==code*100./4095.-50. && value->torque==code*20./4095.-10.);
  }
  for (unsigned kind=0;kind<12;++kind) {
    Frame f;
    if(kind==0)f.can_id=3;
    if(kind==1)f.channel=1;
    if(kind==2)f.extended=true;
    if(kind==3)f.rtr=true;
    if(kind==4)f.error=true;
    if(kind==5)f.fd=true;
    if(kind==6)f.brs=true;
    if(kind==7)f.length=7;
    if(kind==8)f.data.pop_back();
    if(kind==9)f.data[0]=0x12;
    if(kind==10)f.received_steady=0;
    if(kind==11)f.data[0]=0x23;
    bool rejected=false;
    try {(void)surface_research::static_raw_feedback(f);}
    catch(const std::runtime_error &) {rejected=true;}
    assert(rejected);
  }
}
