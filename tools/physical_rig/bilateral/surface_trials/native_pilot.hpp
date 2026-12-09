#pragma once
#include <cmath>
#include <cstdint>
#include <string>
namespace native_pilot {
inline bool broker_address(const std::string &domain,const std::string &backend,
    const std::string &space,const std::string &port,int bitrate,bool fd,double rate,
    int timeout,int duration) {
  return domain=="0" && backend=="serial" && space=="/can/main" &&
    port=="/dev/serial/by-id/usb-HDSC_CDC_Device_00000000050C-if00" &&
    bitrate==1000000 && !fd && rate==1000 && timeout==20 && duration==16000;
}
inline bool driver_address(const std::string &domain,const std::string &space,
    const std::string &bus,double rate,int axis) {
  return domain=="0" && space=="/motor_3" && bus=="/can/main" && rate==500 && axis==3;
}
inline bool driver_transport(const std::string &backend,bool simulated) {
  return backend=="serial" && !simulated;
}
enum class Arm {Wait, Accepted, Expired};
inline Arm arm_result(uint64_t now,uint64_t start,bool armed) {
  if(!start || now<start || now-start>=20000000)return Arm::Expired;
  return armed?Arm::Accepted:Arm::Wait;
}
// Applied to both the private and hardware candidate ordinary TX path. Device
// queries/register transactions keep their registered route checks. B never
// receives an enable or motion target. A's only active target is its fixed
// hold; C's non-neutral force is possible only after the raw guard is armed.
template<class Frame> bool command_allowed(const Frame &f,bool armed) {
  if(f.channel || f.extended || f.rtr || f.error || f.fd || f.brs)return false;
  if(f.id==2047)return true;
  const unsigned axis=f.id&255;
  if(f.id>771 || axis<1 || axis>3)return false;
  bool special=f.length==8;
  for(unsigned i=0;i<7 && special;++i)special=f.data[i]==255;
  if(special && f.data[7]==0xfd)return true;
  if(axis==2)return false;
  if(special && f.data[7]==0xfc)return f.id==axis;
  if(f.id!=axis || f.length!=8 || f.data[0]!=0x7f || f.data[1]!=0xff ||
     f.data[2]!=0x7f || f.data[3]!=0xf0 || f.data[4]!=0)return false;
  const unsigned kd=(unsigned(f.data[5])<<4)|(f.data[6]>>4);
  const unsigned ff=((unsigned(f.data[6])&15)<<8)|f.data[7];
  if(kd==0 && ff==2047)return true; // Existing runtime's neutral enabled idle.
  if(axis==1)return kd==819 && ff==2050;
  if(kd<164 || kd>491)return false;
  const unsigned baseline=unsigned(std::floor(2047.5+2.5*kd*5./4095.+.5));
  return ff<=baseline && baseline-ff<=133 && (armed || ff==baseline);
}
}
