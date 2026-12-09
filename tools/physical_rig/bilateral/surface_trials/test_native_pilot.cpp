#include "native_pilot.hpp"
#include <array>
#include <cassert>
#include <iostream>
struct Frame {
  unsigned id=3,length=8,channel=0;
  bool extended=false,rtr=false,error=false,fd=false,brs=false;
  std::array<unsigned char,8>data{0x7f,0xff,0x7f,0xf0,0,0,0,0};
};
Frame codes(unsigned axis,unsigned kd,unsigned ff) {
  Frame f;f.id=axis;f.data[5]=kd>>4;f.data[6]=((kd&15)<<4)|(ff>>8);f.data[7]=ff;return f;
}
Frame special(unsigned id,unsigned op) {
  Frame f;f.id=id;f.data.fill(255);f.data[7]=op;return f;
}
int main() {
  using namespace native_pilot;
  const std::string port="/dev/serial/by-id/usb-HDSC_CDC_Device_00000000050C-if00";
  assert(broker_address("0","serial","/can/main",port,1000000,false,1000,20,16000));
  assert(!broker_address("209","serial","/can/main",port,1000000,false,1000,20,16000));
  assert(!broker_address("0","sim","/can/main",port,1000000,false,1000,20,16000));
  assert(!broker_address("0","serial","/can/other",port,1000000,false,1000,20,16000));
  assert(!broker_address("0","serial","/can/main","/dev/ttyACM0",1000000,false,1000,20,16000));
  assert(!broker_address("0","serial","/can/main",port,500000,false,1000,20,16000));
  assert(!broker_address("0","serial","/can/main",port,1000000,true,1000,20,16000));
  assert(!broker_address("0","serial","/can/main",port,1000000,false,500,20,16000));
  assert(!broker_address("0","serial","/can/main",port,1000000,false,1000,0,16000));
  assert(!broker_address("0","serial","/can/main",port,1000000,false,1000,20,16001));
  assert(driver_address("0","/motor_3","/can/main",500,3));
  assert(!driver_address("209","/motor_3","/can/main",500,3));
  assert(!driver_address("0","/motor_2","/can/main",500,3));
  assert(!driver_address("0","/motor_3","/can/other",500,3));
  assert(!driver_address("0","/motor_3","/can/main",1000,3));
  assert(!driver_address("0","/motor_3","/can/main",500,2));
  assert(driver_transport("serial",false));assert(!driver_transport("serial",true));assert(!driver_transport("sim",false));
  constexpr uint64_t start=3797000123456789ULL;
  assert(arm_result(start,start,false)==Arm::Wait);
  assert(arm_result(start+19999999,start,true)==Arm::Accepted);
  for(bool ack:{false,true}) {
    assert(arm_result(start+20000000,start,ack)==Arm::Expired);
    assert(arm_result(start+30000000,start,ack)==Arm::Expired);
    assert(arm_result(start-1,start,ack)==Arm::Expired);
  }
  for(bool armed:{false,true}) {
    for(unsigned axis:{1,2,3})for(unsigned mode:{0,256,512,768}) {
      assert(command_allowed(special(axis+mode,0xfd),armed));
      assert(command_allowed(special(axis+mode,0xfc),armed)==(axis!=2 && mode==0));
    }
    assert(command_allowed(codes(1,819,2050),armed));
    assert(command_allowed(codes(1,0,2047),armed));
    assert(!command_allowed(codes(1,819,2049),armed));
    assert(!command_allowed(codes(1,818,2050),armed));
    assert(!command_allowed(codes(2,0,2047),armed));
    assert(!command_allowed(codes(2,819,2050),armed));
    assert(command_allowed(codes(3,0,2047),armed));
    for(unsigned kd:{164,200,328,490,491}) {
      const unsigned baseline=kd<328?2048:2049;
      assert(command_allowed(codes(3,kd,baseline),armed));
      assert(command_allowed(codes(3,kd,baseline-1),armed)==armed);
      assert(command_allowed(codes(3,kd,baseline-133),armed)==armed);
      assert(!command_allowed(codes(3,kd,baseline-134),armed));
      assert(!command_allowed(codes(3,kd,baseline+1),armed));
    }
    assert(!command_allowed(codes(3,163,2048),armed));
    assert(!command_allowed(codes(3,492,2049),armed));
    auto f=codes(3,491,2049);f.data[0]=0x80;assert(!command_allowed(f,armed));
    f=codes(3,491,2049);f.data[3]=0xf1;assert(!command_allowed(f,armed));
    f=codes(3,491,2049);f.fd=true;assert(!command_allowed(f,armed));
    f=codes(3,491,2049);f.channel=1;assert(!command_allowed(f,armed));
    f=codes(3,491,2049);f.length=7;assert(!command_allowed(f,armed));
  }
  std::cout<<"Exact hardware endpoint, late arm acknowledgement, B exclusion and A/C command envelope checks passed\n";
}
