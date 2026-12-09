#include <dm_motor_control/simulation/device.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
using namespace dm_motor::simulation;
int main(){
  unsigned checks=0,different=0;
  for(double delay:{0.,.0008393766969621499,.001013687421799013}){
    DeviceParameters p;p.integration_step=1./32000.;
    p.physics.inertia=.01;p.physics.coulomb_friction=p.physics.static_friction=p.physics.viscous_friction=0.;
    p.feedback_velocity_source="physical";p.feedback_velocity_time_constant=.0018;p.feedback_velocity_delay=delay;
    VirtualMotor motor(p);
    for(int i=0;i<240;++i){
      const double time=i*.002;motor.advance(time);
      const auto command=i==0?dm_motor::special_frame(1,0xfc):i==239?dm_motor::special_frame(1,0xfd):
        i%3==0?dm_motor::query_frame(1):dm_motor::mit_frame(1,{0,0,0,.1,.15*std::sin(i*.13)},p.motor.mapping);
      const auto frames=motor.receive(command,time);assert(frames.size()==1);
      const auto before=motor.state();const double clock=motor.time();
      const auto report=motor.feedback();const auto packet=dm_motor::feedback_frame(p.motor.id,p.motor.master,report,p.motor.mapping);
      assert(packet.id==frames[0].id && packet.data==frames[0].data);
      for(int j=0;j<5;++j)assert(motor.feedback().v==report.v);
      assert(motor.time()==clock && motor.state().position==before.position && motor.state().velocity==before.velocity);
      const auto decoded=dm_motor::decode_feedback(frames[0],1,0,p.motor.mapping);assert(decoded);
      const double step=2*p.motor.mapping.v/4095.;
      assert(report.v>=decoded->v-1e-12 && report.v<decoded->v+step+1e-12);
      if(std::abs(report.v-before.velocity)>1e-5)++different;
      ++checks;
    }
  }
  assert(different>400);
  std::cout<<checks<<" same-instant query/MIT/enable/disable packet regenerations and read-only state checks; filtered reports differ from current physical velocity\n";
}
