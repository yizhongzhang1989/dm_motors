#include "ordinary_k20_cp82d32_26_profile.hpp"
#include <dm_motor_control/simulation/device.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
template<class F>void rejects(F f){bool bad=false;try{f();}catch(const std::exception&){bad=true;}assert(bad);}
int main(int argc,char**argv){
  assert(argc==2);unsigned negative=0,checks=0,encoded_sensor_differs=0;
  for(double k:{20.,500.}){
    auto c=YAML::LoadFile(argv[1]);c["progress_assist_mode"]=33;c["stiffness"]=k;
    c["spring_high_frequency_ratio"]=k==20.?1.75:.1;c["spring_transition_time"]=.5;
    ordinary_k20_c26::read_selection(c);
    for(const auto field:{"spring_high_frequency_ratio","spring_transition_time","local_damping","coupling_damping"}){
      auto bad=YAML::Clone(c);bad[field]=c[field].as<double>()+.001;
      rejects([&]{ordinary_k20_c26::read_selection(bad);});++negative;
    }
    for(const auto field:{"nearest_feedforward","zero_start_spring"}){
      auto bad=YAML::Clone(c);bad[field]=!c[field].as<bool>();
      rejects([&]{ordinary_k20_c26::read_selection(bad);});++negative;
    }
    auto bad=YAML::Clone(c);bad["stiffness"]=1000.;bad["spring_high_frequency_ratio"]=.05;bad["spring_transition_time"]=1.5;
    rejects([&]{ordinary_k20_c26::read_selection(bad);});++negative;
  }
  using namespace dm_motor::simulation;
  for(double origin:{-334.27,-12.5002,0.,12.4998,7.38}){
    for(double sensor_period:{0.,.001}){
      for(double delay:{0.,.0008393766969621499,.001013687421799013}){
        DeviceParameters p;p.integration_step=1./32000.;p.motor.mapping.p=12.5;p.motor.mapping.v=50.;
        p.physics.initial_position=origin;p.physics.inertia=.01;
        p.physics.coulomb_friction=p.physics.static_friction=p.physics.viscous_friction=0.;
        p.feedback_velocity_source="physical";p.feedback_velocity_time_constant=.0018;p.feedback_velocity_delay=delay;
        p.encoder_sample_period=sensor_period;p.encoder_resolution=sensor_period>0?1e-5:0.;
        VirtualMotor motor(p);
        for(int i=0;i<240;++i){
          const double time=i*.002;motor.advance(time);
          const auto command=i==0?dm_motor::special_frame(1,0xfc):i==239?dm_motor::special_frame(1,0xfd):
            i%3==0?dm_motor::query_frame(1):dm_motor::mit_frame(1,{0,0,0,.1,.15*std::sin(i*.13)},p.motor.mapping);
          const auto frames=motor.receive(command,time);assert(frames.size()==1);
          const auto before=motor.state();const double clock=motor.time(),sensor=motor.encoder_position();
          const auto report=motor.feedback();const auto packet=dm_motor::feedback_frame(p.motor.id,p.motor.master,report,p.motor.mapping);
          assert(packet.id==frames[0].id && packet.data==frames[0].data);
          for(int j=0;j<5;++j){assert(motor.feedback().p==report.p && motor.feedback().v==report.v);}
          assert(motor.time()==clock && motor.encoder_position()==sensor && motor.state().position==before.position && motor.state().velocity==before.velocity);
          const auto decoded=dm_motor::decode_feedback(frames[0],1,0,p.motor.mapping);assert(decoded);
          const double step=2*p.motor.mapping.p/65535.;
          assert(report.p>=decoded->p-1e-12 && report.p<=decoded->p+step+1e-12);
          if(std::abs(sensor-before.position)>1e-7){++encoded_sensor_differs;}
          ++checks;
        }
      }
    }
  }
  assert(checks==7200 && encoded_sensor_differs>2000);
  std::cout<<"Two selected profiles, "<<negative<<" negative selections; "<<checks
    <<" read-only exact packet regenerations including turn boundaries and retained encoder effects\n";
}
