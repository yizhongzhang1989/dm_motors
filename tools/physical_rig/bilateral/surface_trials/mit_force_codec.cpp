#include <dm_motor_control/core.hpp>
#include <iostream>
#include <iomanip>
#include <cmath>
#include <stdexcept>
int main()
{
  dm_motor::Mapping map{12.5,50.,10.};
  unsigned sequence; dm_motor::Command requested;
  while(std::cin>>sequence>>requested.p>>requested.v>>requested.kp>>requested.kd>>requested.t) {
    dm_motor::validate_command(requested,map,dm_motor::resolve_limits(map,{}));
    const auto frame=dm_motor::mit_frame(3,requested,map);
    const auto decoded=dm_motor::decode_mit(frame,map);
    if(frame.id!=3 || frame.length!=8 || decoded.kp!=0 || decoded.kd!=5)throw std::runtime_error("Changed native MIT identity/gains");
    const double bound=std::max(std::abs(decoded.kd*(decoded.v-.1)+decoded.t),std::abs(decoded.kd*(decoded.v+.1)+decoded.t));
    if(bound>.8)throw std::runtime_error("Full native torque exceeds bound");
    std::cout<<sequence<<" ";
    for(auto b:frame.data)std::cout<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(b);
    std::cout<<std::dec<<" "<<std::setprecision(17)<<bound<<"\n";
  }
}
