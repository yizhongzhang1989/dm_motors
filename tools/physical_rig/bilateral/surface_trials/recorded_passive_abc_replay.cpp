// Offline recorded-command prediction; no ROS, socket or hardware transport.
// Reuse existing VirtualMotor, Coupling and in-memory fixture bootstrap unchanged.
#include <dm_motor_control/simulation/model.hpp>
#include "coupling.hpp"
#include "onset_coupled_step.hpp"
#include "feedback_runtime.hpp"
#include "ac_contact_scenario.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <vector>
namespace {
using Tick=int64_t;
constexpr double dt=1./32000.;
void require(bool ok,const char* why){if(!ok)throw std::invalid_argument(why);}
std::string bytes(const dm_motor::Frame& f){std::ostringstream o;o<<std::hex<<std::setfill('0');for(auto b:f.data)o<<std::setw(2)<<unsigned(b);return o.str();}
struct Event{Tick tick;size_t axis;dm_motor::Frame frame;};
dm_motor::Frame frame(size_t axis,const std::string& hex){
 require(axis<3 && hex.size()==16 && hex.find_first_not_of("0123456789abcdef")==std::string::npos,"Invalid axis/hex");
 dm_motor::Frame f{};f.id=axis+1;f.length=8;
 for(size_t i=0;i<8;++i)f.data[i]=std::stoul(hex.substr(i*2,2),nullptr,16);
 if(f.data==dm_motor::query_frame(axis+1).data)f.id=0x7ff;
 else if(std::all_of(f.data.begin(),f.data.begin()+7,[](uint8_t b){return b==255;}))
  require(f.data[7]==0xfc || f.data[7]==0xfd,"Only FC/FD special frames permitted");
 else {const auto c=dm_motor::decode_mit(f,{12.5,50.,10.});require(c.kp<41 && c.kd<1.26 && std::abs(c.v)<.5 && std::abs(c.t)<.8 && (axis==2 || c.kp==0),"Unexpected MIT envelope");}
 return f;
}
std::ofstream output(const std::string& p){std::ifstream exists(p);require(!exists.good(),"Output already exists");std::ofstream o(p);require(bool(o),"Cannot open output");o<<std::setprecision(17);return o;}
}
int main(int argc,char** argv){try{
 require(argc==5,"Require models,case,eventCSV,outputCSV");
 const auto models=YAML::LoadFile(argv[1]),c=YAML::LoadFile(argv[2]);
 require(c["offline_only"].as<bool>() && c["no_new_hardware_admission"].as<bool>(),"Explicit offline scope required");
 const bool passive=c["passive_ac"] && c["passive_ac"].as<bool>();
 const auto initial=c["initial_positions"].as<std::vector<double>>();require(initial.size()==3,"Three initial positions required");
 const Tick finish=c["finish_tick"].as<Tick>();require(finish>0 && finish<=40*32000,"Finite <=40s replay");
 std::array<dm_motor::simulation::DeviceParameters,3> pars;
 for(size_t i=0;i<3;++i){auto& p=pars[i];p=dm_motor::simulation::device_parameters(dm_motor::simulation::motor_model_values(models,"motor_"+std::to_string(i+1)));
  p.motor.id=i+1;p.motor.master=0;p.motor.mode=dm_motor::Mode::Mit;p.integration_step=dt;
  p.physics.initial_position=initial[i];p.physics.initial_velocity=0;p.physics.lower_limit=-1e6;p.physics.upper_limit=1e6;
  require(p.motor.mapping.p==12.5 && p.motor.mapping.v==50. && p.motor.mapping.t==10. && p.persistence_file.empty(),"Fixed codec, no persistence");
  require(p.physics.gravity_torque==0 && p.physics.joint_stiffness==0 && p.physics.load_torque==0 && p.encoder_resolution==0 && p.encoder_noise_stddev==0 && p.encoder_sample_period==0,"Unselected external load or encoder");
 }
 const auto shaft=models["couplings"]["ac"];dm_motor::simulation::validate_model_evidence(shaft["evidence"]);
 require(shaft["direction"].as<double>()==-1 && shaft["axes"].as<std::vector<std::string>>()==std::vector<std::string>{"motor_1","motor_3"},"Opposite A/C coupling required");
 three_motor_rig::Coupling link;
 link.stiffness=shaft["stiffness"].as<double>();link.damping=shaft["damping"].as<double>();link.half_gap=shaft["half_gap"].as<double>();
 const int phase=models["ab_torque_geometry"]["phase"].as<int>();require(phase>=-1 && phase<=1,"Invalid phase");
 link.offset=initial[0]+initial[2]-phase*link.half_gap;
 if(c["fixed_coupling_offset"]){
  const double offset=c["fixed_coupling_offset"].as<double>();
  require(std::isfinite(offset) && std::abs(offset)<50.,"Invalid fixed shaft offset");
  link.offset=offset;
 }
 link.validate();
 const double lower_stiffness=c["lower_stiffness"].as<double>();require(lower_stiffness==200. || lower_stiffness==20000.,"Fixed historical wall prior required");
 std::vector<Event> events;std::string line;std::ifstream in(argv[3]);require(bool(in)&&bool(std::getline(in,line))&&line=="tick,axis,hex","Exact event header required");
 while(std::getline(in,line)){std::istringstream s(line);Tick tick;size_t axis;char x,y;std::string hex;require(bool(s>>tick>>x>>axis>>y>>hex)&&x==','&&y==','&&(s>>std::ws).eof(),"Invalid event row");require(tick>=0 && tick<=finish && axis>=1 && axis<=3 && (events.empty()||tick>=events.back().tick),"Invalid event chronology");events.push_back({tick,axis-1,frame(axis-1,hex)});}
 require(events.size()==c["event_count"].as<size_t>() && !events.empty(),"Event count mismatch");
 std::vector<Tick> samples;std::ifstream samplefile(c["sample_ticks"].as<std::string>());
 Tick tick;while(samplefile>>tick){require(tick>=0 && tick<=finish && (samples.empty()||tick>samples.back()),"Invalid sample tick");samples.push_back(tick);}
 require(samplefile.eof() && !samples.empty() && samples.front()==0 && samples.back()==finish,"Complete sample clock required");
 using dm_motor::simulation::VirtualMotor;
 std::array<VirtualMotor,3> motors{{VirtualMotor(pars[0]),VirtualMotor(pars[1]),VirtualMotor(pars[2])}};
 std::unique_ptr<three_motor_rig::FeedbackRuntime> bootstrap;
 const bool fixture_bootstrap=c["fixture_bootstrap"].as<bool>();
 const bool recorded_startup=c["recorded_startup"] && c["recorded_startup"].as<bool>();
 require(!(fixture_bootstrap && recorded_startup),"Select exactly one startup mode");
 if(fixture_bootstrap || recorded_startup){
  dm_motor::Frame b{};b.id=0x7ff;b.length=8;b.data[0]=3;b.data[2]=0x55;b.data[3]=32;
  const float bandwidth=40.;uint32_t raw;std::memcpy(&raw,&bandwidth,sizeof(raw));for(unsigned i=0;i<4;++i)b.data[4+i]=(raw>>(8*i))&255;
  motors[2].receive(b,0);if(fixture_bootstrap)bootstrap=std::make_unique<three_motor_rig::FeedbackRuntime>(motors,false,true,true,true);
 }
 auto out=output(argv[4]);auto rx=output(std::string(argv[4])+".rx.csv");
 out<<"time,coupling_delta,coupling_extension,coupling_torque1,coupling_torque3,coupling_energy,coupling_dissipation";
 for(size_t i=1;i<=3;++i)for(const auto* name:{"q_truth","v_truth","t_truth","plant_friction","external_torque","status","mos_temperature","rotor_temperature"})out<<','<<name<<i;
 out<<'\n';rx<<"event_index,tick,axis,command_hex,feedback_hex\n";
 std::array<double,3> peaks_v{},peaks_q{},peaks_t{};std::array<Tick,3> first_speed{{-1,-1,-1}},first_travel{{-1,-1,-1}};
 size_t next=0,sample=0;double peak_wall=0;
 double max_force_residual=0,max_work_residual=0,min_dissipation=0;int maximum_depth=0;size_t coupled_steps=0;
 for(Tick k=0;k<=finish;++k){const double now=k*dt;
  while(next<events.size() && events[next].tick==k){const auto& e=events[next];const auto replies=motors[e.axis].receive(e.frame,now);require(replies.size()==1,"Expected one reply per command");rx<<next<<','<<k<<','<<e.axis+1<<','<<bytes(e.frame)<<','<<bytes(replies.front())<<'\n';++next;}
  const auto force=link.evaluate(motors[0].state().position,motors[0].state().velocity,motors[2].state().position,motors[2].state().velocity);
  // Same lower-wall adjustment as ordinary_k20_c26::wall; upper remains K200/D2.
  const auto& b=motors[1].state();auto wall=ac_contact::wall(b.position,b.velocity,true);
  wall.lower_torque=wall.lower_penetration<0 ? std::max(0.,-lower_stiffness*wall.lower_penetration-2.*b.velocity):0.;
  const std::array<double,3> external{{force.torque1,wall.torque(),force.torque3+0.}};peak_wall=std::max(peak_wall,std::abs(wall.torque()));
  for(size_t i=0;i<3;++i)motors[i].external_torque(external[i],2*dt,now);
  if(sample<samples.size() && samples[sample]==k){out<<now<<','<<motors[0].state().position+motors[2].state().position-link.offset<<','<<force.extension<<','<<force.torque1<<','<<force.torque3<<','<<force.energy<<','<<force.dissipation;
   for(size_t i=0;i<3;++i){const auto& s=motors[i].state();out<<','<<s.position<<','<<s.velocity<<','<<s.motor_torque<<','<<s.friction_torque<<','<<external[i]<<','<<unsigned(motors[i].status())<<','<<s.mos_temperature<<','<<s.rotor_temperature;}
   out<<'\n';++sample;
  }
  for(size_t i=0;i<3;++i){const auto& s=motors[i].state();peaks_v[i]=std::max(peaks_v[i],std::abs(s.velocity));peaks_q[i]=std::max(peaks_q[i],std::abs(s.position-initial[i]));peaks_t[i]=std::max(peaks_t[i],std::abs(s.motor_torque));if(first_speed[i]<0 && std::abs(s.velocity)>.5)first_speed[i]=k;if(first_travel[i]<0 && std::abs(s.position-initial[i])>.2)first_travel[i]=k;
   require(std::isfinite(s.position)&&std::isfinite(s.velocity)&&std::isfinite(s.motor_torque)&&peaks_v[i]<4. && peaks_q[i]<2. && peaks_t[i]<5.,"Offline numerical envelope exceeded; partial prediction retained");}
  if(k<finish) {
   if(passive) {
    std::array<VirtualMotor,2> pair{motors[0],motors[2]};
    const auto solved=surface_research::coupled_step(pair,link,k*dt,(k+1)*dt);
    require(std::abs(solved.force_residual)<=1e-10 && std::abs(solved.work_residual)<=1e-12 && solved.dissipation>=-1e-18,"Original passive coupling work bound failed");
    max_force_residual=std::max(max_force_residual,std::abs(solved.force_residual));
    max_work_residual=std::max(max_work_residual,std::abs(solved.work_residual));
    min_dissipation=std::min(min_dissipation,solved.dissipation);maximum_depth=std::max(maximum_depth,solved.depth);++coupled_steps;
    motors[0]=std::move(pair[0]);motors[2]=std::move(pair[1]);motors[1].advance((k+1)*dt);
   } else for(auto& motor:motors)motor.advance((k+1)*dt);
  }
 }
 require(next==events.size() && sample==samples.size(),"Unconsumed events/samples");
 std::cout<<std::setprecision(17)<<"{\"complete\":true,\"events\":"<<next<<",\"samples\":"<<sample<<",\"peak_wall\":"<<peak_wall<<",\"axes\":[";
 for(size_t i=0;i<3;++i){if(i)std::cout<<',';std::cout<<"{\"speed\":"<<peaks_v[i]<<",\"travel\":"<<peaks_q[i]<<",\"torque\":"<<peaks_t[i]<<",\"first_speed_tick\":"<<first_speed[i]<<",\"first_travel_tick\":"<<first_travel[i]<<",\"final_status\":"<<unsigned(motors[i].status())<<'}';}
 std::cout<<"]";
 if(passive)std::cout<<",\"passive_coupling\":{\"steps\":"<<coupled_steps<<",\"force_residual\":"<<max_force_residual<<",\"work_residual\":"<<max_work_residual<<",\"minimum_dissipation\":"<<min_dissipation<<",\"maximum_depth\":"<<maximum_depth<<'}';
 std::cout<<"}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
