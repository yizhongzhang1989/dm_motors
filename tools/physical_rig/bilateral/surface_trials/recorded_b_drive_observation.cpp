// Offline only. Same plant replay with raw reply observations; never a hardware path.
// This executable has no ROS node, socket, transport or hardware destination.
#include <dm_motor_control/simulation/model.hpp>
#include <dm_motor_control/core.hpp>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
namespace {
using Tick=int64_t;
constexpr double dt=1./32000.;
void require(bool ok,const char *why){if(!ok)throw std::invalid_argument(why);}
struct Event{Tick tick;dm_motor::Frame frame;};
std::string hex(const dm_motor::Frame &f){
 require(f.length==8,"Expected8 reply bytes");
 std::ostringstream s;s<<std::hex<<std::setfill('0');
 for(size_t i=0;i<8;++i)s<<std::setw(2)<<unsigned(f.data[i]);
 return s.str();
}
dm_motor::Frame frame(const std::string &hex){
 require(hex.size()==16 && hex.find_first_not_of("0123456789abcdef")==std::string::npos,"Expected8 lowercase hex bytes");
 dm_motor::Frame f{};f.id=2;f.length=8;
 for(size_t i=0;i<8;++i)f.data[i]=std::stoul(hex.substr(2*i,2),nullptr,16);
 if(f.data==dm_motor::query_frame(2).data)f.id=0x7ff;
 else if(std::all_of(f.data.begin(),f.data.begin()+7,[](uint8_t b){return b==255;}))
  require(f.data[7]==0xfc || f.data[7]==0xfd,"Only FC/FD special frames allowed");
 else {const auto t=dm_motor::decode_mit(f,{12.5,50.,10.});require(t.kp==0 && t.kd<=1.001 && std::abs(t.v)<.5 && std::abs(t.t)<.8,"Unselected B MIT envelope");}
 return f;
}
}
int main(int argc,char **argv){try{
 require(argc==5,"Require models,case,eventCSV,outputCSV");
 const auto models=YAML::LoadFile(argv[1]),c=YAML::LoadFile(argv[2]);
 require(c["offline_only"].as<bool>() && c["no_new_hardware_admission"].as<bool>(),"Explicit offline scope required");
 auto p=dm_motor::simulation::device_parameters(dm_motor::simulation::motor_model_values(models,"motor_2"));
 p.motor.id=2;p.motor.master=0;p.motor.mode=dm_motor::Mode::Mit;p.integration_step=dt;
 p.physics.initial_position=c["initial_position"].as<double>();p.physics.initial_velocity=0;
 p.physics.lower_limit=-1e6;p.physics.upper_limit=1e6;
 require(p.motor.mapping.p==12.5 && p.motor.mapping.v==50. && p.motor.mapping.t==10. && p.persistence_file.empty(),"Fixed codec and no persistent device state required");
 require(p.physics.gravity_torque==0 && p.physics.joint_stiffness==0 && p.physics.load_torque==0,"Standalone B requires no external load");
 const Tick finish=c["finish_tick"].as<Tick>();require(finish>0 && finish<=40*32000,"Finite<=40s replay");
 std::ifstream input(argv[3]);std::string line;require(bool(input)&&bool(std::getline(input,line))&&line=="tick,hex","Exact event header required");
 std::vector<Event> events;
 while(std::getline(input,line)){
  const auto pos=line.find(',');require(pos!=std::string::npos&&line.find(',',pos+1)==std::string::npos,"Two event columns required");
  size_t used=0;const auto tick=std::stoll(line.substr(0,pos),&used);require(used==pos&&tick>=0&&tick<=finish&&(events.empty()||tick>=events.back().tick),"Invalid event chronology");
  events.push_back({tick,frame(line.substr(pos+1))});
 }
 require(!events.empty()&&events.size()==c["event_count"].as<size_t>(),"Event count differs");
 dm_motor::simulation::VirtualMotor motor(p);
 if(c["model_initial_enabled"].as<bool>()){
  motor.receive(dm_motor::mit_frame(2,{},p.motor.mapping),0);
  motor.receive(dm_motor::special_frame(2,0xfc),0);
 }
 std::ifstream existing(argv[4]);require(!existing.good(),"Output exists");
 std::ofstream out(argv[4]);require(bool(out),"Cannot open output");
 out<<std::setprecision(17)<<"time,q,v,torque,friction,status\n";
 const std::string observed_path=std::string(argv[4])+".rx.csv";
 std::ifstream observed_exists(observed_path);require(!observed_exists.good(),"Observation output exists");
 std::ofstream observed(observed_path);require(bool(observed),"Cannot open observation output");
 observed<<"tick,event_index,reply_can_id,command_hex,feedback_hex\n";
 size_t next=0;double peak_v=0,peak_t=0,peak_q=0;
 for(Tick tick=0;tick<=finish;++tick){
  const double now=tick*dt;
  while(next<events.size()&&events[next].tick==tick){
   const auto replies=motor.receive(events[next].frame,now);require(replies.size()==1,"B frame did not produce exactly one reply");
   observed<<tick<<','<<next<<','<<replies[0].id<<','<<hex(events[next].frame)<<','<<hex(replies[0])<<'\n';++next;
  }
  const auto &s=motor.state();peak_v=std::max(peak_v,std::abs(s.velocity));peak_t=std::max(peak_t,std::abs(s.motor_torque));peak_q=std::max(peak_q,std::abs(s.position-p.physics.initial_position));
  require(std::isfinite(s.position)&&std::isfinite(s.velocity)&&std::isfinite(s.motor_torque)&&peak_q<1.&&peak_v<2.&&peak_t<1.,"Offline replay numerical envelope exceeded");
  if(tick%16==0||tick==finish)out<<now<<','<<s.position<<','<<s.velocity<<','<<s.motor_torque<<','<<s.friction_torque<<','<<unsigned(motor.status())<<'\n';
  if(tick<finish)motor.advance((tick+1)*dt);
 }
 require(next==events.size(),"Unconsumed replay events");
 std::cout<<std::setprecision(17)<<"{\"complete\":true,\"events\":"<<next<<",\"peak_v\":"<<peak_v<<",\"peak_torque\":"<<peak_t<<",\"peak_displacement\":"<<peak_q<<",\"final_status\":"<<unsigned(motor.status())<<"}\n";
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
