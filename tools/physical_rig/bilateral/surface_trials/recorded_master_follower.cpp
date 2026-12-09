// Offline conditional B dynamics. A feedback and scheduling are exogenous.
// This is not a three-axis or bilateral stability qualification.
#include "dm_motor_bilateral_control/known_free_targets.hpp"
#include "dm_motor_bilateral_control/own_lowpass_damping_reference.hpp"
#include "dm_motor_bilateral_control/ordinary_k20_research_profile.hpp"
#include "dm_motor_control/simulation/model.hpp"
#include "dm_motor_control/simulation/device.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
using namespace dm_motor_bilateral_control;
using dm_motor::simulation::VirtualMotor;
void require(bool v,const std::string& why){if(!v)throw std::runtime_error(why);}
std::vector<std::string> split(const std::string& line){std::vector<std::string> r;std::stringstream s(line);std::string x;while(std::getline(s,x,','))r.push_back(x);if(!line.empty()&&line.back()==',')r.emplace_back();return r;}
struct Event{int kind{};double time{},receive{};uint64_t sequence{};double q{},v{},tau{},native{};uint64_t sa{},sb{},ta{},tb{};double common{},va{},vb{},ffa{},ffb{};int special{};uint64_t driver{};std::string frame;size_t order{};};
struct Packet{Sample sample;double native{};unsigned status{};double full{};};
std::string hex(const dm_motor::Frame& f){std::ostringstream s;s<<std::hex<<std::setfill('0');for(auto x:f.data)s<<std::setw(2)<<unsigned(x);return s.str();}
int rank(int kind){if(kind==8)return 0;if(kind==5)return 1;if(kind==6)return 2;return 3;}
int main(int argc,char**argv){try{
 require(argc==6,"engine INPUT_DIR MODELS CASE OUTPUT_DIR actual_feedback|closed_loop");
 const std::string input=argv[1],out=argv[4];const bool recorded=std::string(argv[5])=="actual_feedback";require(recorded||std::string(argv[5])=="closed_loop","Unknown mode");
 auto conf=YAML::LoadFile(input+"/config.json"),model=YAML::LoadFile(argv[2]),test=YAML::LoadFile(argv[3]);
 const double epoch=conf["epoch"].as<double>();
 const double command_delay=test["command_delay"].as<double>(),feedback_delay=test["feedback_delay"].as<double>();
 require(command_delay>=1./32000.&&command_delay<=.02&&feedback_delay>=1./32000.&&feedback_delay<=.02,"Finite explicit model delays");
 const std::array<double,2> origins{{conf["origins"][0].as<double>(),conf["origins"][1].as<double>()}};
 auto values=dm_motor::simulation::motor_model_values(model,"motor_2");
 values["initial_position"]=origins[1];values["initial_velocity"]=0.;values["integration_step"]=1./32000.;
 auto pars=dm_motor::simulation::device_parameters(values);
 require(pars.motor.mapping.p==12.5&&pars.motor.mapping.v==50.&&pars.motor.mapping.t==10.,"Exact hardware protocol mapping required");
 std::ofstream effective(out+"/effective-model.yaml");require(bool(effective),"effective model output");effective<<values;
 pars.motor.id=2;pars.motor.master=0;pars.motor.mode=dm_motor::Mode::Mit;pars.integration_step=1./32000.;
 pars.physics.initial_position=origins[1];pars.physics.initial_velocity=0.;VirtualMotor motor(pars);
 const auto initial=dm_motor::decode_feedback(dm_motor::feedback_frame(2,0,motor.feedback(),pars.motor.mapping),2,0,pars.motor.mapping);require(bool(initial),"Initial feedback codec");
 double last_native=initial->p,unwrapped=origins[1];const double period=25.*65536./65535.;
 std::vector<Event> ev;std::string line;std::ifstream f(input+"/events.csv");require(bool(f),"events missing");std::getline(f,line);
 while(std::getline(f,line)){auto a=split(line);require(a.size()==20,"event schema");Event e;e.kind=std::stoi(a[0]);e.time=std::stod(a[1]);e.receive=std::stod(a[2]);e.sequence=std::stoull(a[3]);e.q=std::stod(a[4]);e.v=std::stod(a[5]);e.tau=std::stod(a[6]);e.native=std::stod(a[7]);e.sa=std::stoull(a[8]);e.sb=std::stoull(a[9]);e.ta=std::stoull(a[10]);e.tb=std::stoull(a[11]);e.common=std::stod(a[12]);e.va=std::stod(a[13]);e.vb=std::stod(a[14]);e.ffa=std::stod(a[15]);e.ffb=std::stod(a[16]);e.special=std::stoi(a[17]);e.driver=std::stoull(a[18]);e.frame=a[19];e.order=ev.size();ev.push_back(e);
  if(e.kind==4){e.kind=8;e.time+=command_delay;e.order=ev.size();ev.push_back(e);}
 }
 std::ifstream g(input+"/B-receives.csv");require(bool(g),"B receives missing");std::getline(g,line);
 while(std::getline(g,line)){auto a=split(line);require(a.size()==6,"B schema");Event e;e.receive=std::stod(a[0]);e.sequence=std::stoull(a[1]);e.q=std::stod(a[2]);e.v=std::stod(a[3]);e.tau=std::stod(a[4]);e.native=std::stod(a[5]);e.kind=5;e.time=e.receive-feedback_delay;e.order=ev.size();ev.push_back(e);e.kind=6;e.time=e.receive;e.order=ev.size();ev.push_back(e);}
 std::stable_sort(ev.begin(),ev.end(),[](auto&a,auto&b){if(a.time!=b.time)return a.time<b.time;return rank(a.kind)<rank(b.kind);});require(ev.front().time>=epoch,"Replay epoch before all generated packets");
 Settings settings;settings.control_mode=ControlMode::DifferentialTorque;settings.coupling_mode=CouplingMode::Bilateral;settings.stiffness=20.;settings.local_damping=.5;settings.coupling_damping=.25;settings.direction=1;settings.research_margin_064=true;settings.research_overrun_range=true;settings.research_slave_overrun_brake=true;settings.research_native_lowpass=true;settings.friction_compensation_fraction=0.;settings.validate();
 std::array<AxisLimits,2> limits{};for(auto& limit:limits)limit.mapping={12.5,50.,10.};FeedbackPairs pairs;std::array<Sample,2> latest{};std::array<bool,2> seen{};std::array<double,2> native{};
 std::array<PeerVelocityFilter,2> peer;std::array<surface_research::OwnLowpassDampingReference,2> own;
 surface_research::KnownFreeFollower follower(conf["lower"].as<double>(),conf["upper"].as<double>(),false);
 std::map<uint64_t,Packet> packets;std::map<uint64_t,dm_motor::Command> targets;std::map<uint64_t,dm_motor::Frame> sends;
 dm_motor::Command held{};double max_error=0.,max_common_error=0.,speed_peak=0.,travel_peak=0.,torque_peak=0.,max_native=0.;
 uint64_t controls=0,send_count=0,callback_a=0,callback_b=0,rx_count=0;bool failed=false,emergency_applied=false;double fail_time=-1,emergency_at=-1,disabled_at=-1;std::string reason;
 std::ofstream plant(out+"/plant.csv"),rx(out+"/received.csv"),control(out+"/control.csv"),tx(out+"/sent.csv");require(bool(plant)&&bool(rx)&&bool(control)&&bool(tx),"output files");
 for(auto* s:{&plant,&rx,&control,&tx})*s<<std::setprecision(17);
 plant<<"time,q,v,torque,status\n";rx<<"time,sequence,position,velocity,torque,native,full,status\n";control<<"time,sequence,common,qa,qb,va,vb,ffa,ffb,native_a,native_b\n";tx<<"time,source,kind,full,frame\n";
 auto fail=[&](double when,const std::string& why){if(!failed){failed=true;fail_time=when;reason=why;emergency_at=when+command_delay;follower.reset();}};
 auto apply_emergency=[&](double at){motor.receive(dm_motor::special_frame(2,0xfd),at-epoch);held={};emergency_applied=true;disabled_at=at;tx<<at<<",0,253,0,fffffffffffffffd\n";};
 auto check_truth=[&](double at){const auto& s=motor.state();speed_peak=std::max(speed_peak,std::abs(s.velocity));travel_peak=std::max(travel_peak,std::abs(s.position-origins[1]));torque_peak=std::max(torque_peak,std::abs(s.motor_torque));if(std::abs(s.velocity)>=.5)fail(at,"true_speed");else if(std::abs(s.position-origins[1])>=.2)fail(at,"true_travel");else if(std::abs(s.motor_torque)>=.8)fail(at,"true_motor_torque");};
 double now=epoch,next_plant=epoch;size_t index=0;
 while(index<ev.size()){
  const auto& e=ev[index];if(failed&&emergency_applied&&e.time>disabled_at+2.){while(now<disabled_at+2.){now=std::min(disabled_at+2.,now+1./32000.);motor.advance(now-epoch);check_truth(now);}plant<<now<<','<<motor.state().position<<','<<motor.state().velocity<<','<<motor.state().motor_torque<<','<<unsigned(motor.status())<<'\n';break;}
  if(!recorded){while(now<e.time){double to=std::min(e.time,now+1./32000.);if(failed&&!emergency_applied)to=std::min(to,emergency_at);require(to>=now,"physical time order");motor.advance(to-epoch);now=to;check_truth(now);if(failed&&!emergency_applied&&now>=emergency_at)apply_emergency(now);
    if(now>=next_plant){plant<<now<<','<<motor.state().position<<','<<motor.state().velocity<<','<<motor.state().motor_torque<<','<<unsigned(motor.status())<<'\n';next_plant=now+.0005;}
   }}else now=e.time;
  if(e.kind==5){Packet p;if(recorded){p={{e.receive,e.q,e.v,e.tau,e.sequence},e.native,1,0.};}else{
    const auto decoded=dm_motor::decode_feedback(dm_motor::feedback_frame(2,0,motor.feedback(),pars.motor.mapping),2,0,pars.motor.mapping);require(bool(decoded),"sample codec");const double delta=std::remainder(decoded->p-last_native,period);require(std::abs(delta)<.02,"B unwrap jump");unwrapped+=delta;last_native=decoded->p;p={{e.receive,unwrapped,decoded->v,decoded->t,e.sequence},decoded->p,decoded->status,0.};
    p.full=p.status?held.kp*(held.p-p.native)+held.kd*(held.v-p.sample.velocity)+held.t:0.;if(std::abs(p.full)>.8)fail(now,"received_full_native");
   }require(packets.emplace(e.sequence,p).second,"duplicate generated packet");
  }else if(e.kind==6){auto p=packets.at(e.sequence);rx<<e.receive<<','<<e.sequence<<','<<p.sample.position<<','<<p.sample.velocity<<','<<p.sample.torque<<','<<p.native<<','<<p.full<<','<<p.status<<'\n';++rx_count;
  }else if(e.kind==1||e.kind==2){const size_t i=e.kind-1;Packet p=e.kind==1||recorded?Packet{{e.receive,e.q,e.v,e.tau,e.sequence},e.native,1,0.}:packets.at(e.sequence);
   pairs.push(i,p.sample);latest[i]=p.sample;native[i]=p.native;seen[i]=true;i==0?++callback_a:++callback_b;
  }else if(e.kind==3&&!failed){
   require(seen[0]&&seen[1]&&latest[0].sequence==e.sa&&latest[1].sequence==e.sb,"exact callback to control sequence");
   auto common=pairs.common_time_positions(e.receive,.020,.008);require(bool(common),"common time missing");max_common_error=std::max(max_common_error,std::abs(common->time-e.common));require(common->time==e.common,"original common-time selection");
   auto references=latest;std::array<double,2> filtered{},extra{};
   for(size_t i=0;i<2;++i){double centered=std::clamp(latest[i].velocity+50./4095.,-50.,50.);filtered[i]=peer[i].update(centered,latest[i].time);references[i].velocity=filtered[i];extra[i]=own[i].update(latest[i].time,centered);}
   auto desired=shared_reference_targets(references,origins,settings);for(size_t i=0;i<2;++i)desired[i].t=extra[i];
   auto output=surface_research::known_free_targets(follower,desired,latest,limits,settings,1.,{},*common,origins,filtered);
   std::array<std::optional<t7_research::NativeFeedback>,2> nf;for(size_t i=0;i<2;++i)nf[i]=t7_research::NativeFeedback{latest[i],native[i]};
   try{(void)ordinary_k20_research::native_estimates(output.targets,latest,limits,nf);}catch(const std::exception&){fail(now,"prepublication_full_native");}
   const double error=std::max({std::abs(output.targets[0].v-e.va),std::abs(output.targets[1].v-e.vb),std::abs(output.targets[0].t-e.ffa),std::abs(output.targets[1].t-e.ffb)});max_error=std::max(max_error,error);if(recorded)require(error<2e-12,"actual full target replay mismatch");
   require(targets.emplace(e.tb,output.targets[1]).second,"duplicate source sequence");++controls;max_native=std::max({max_native,std::abs(output.estimated_torque[0]),std::abs(output.estimated_torque[1])});
   control<<e.time<<','<<e.sequence<<','<<common->time<<','<<common->position[0]<<','<<common->position[1]<<','<<output.targets[0].v<<','<<output.targets[1].v<<','<<output.targets[0].t<<','<<output.targets[1].t<<','<<output.estimated_torque[0]<<','<<output.estimated_torque[1]<<'\n';
  }else if(e.kind==4&&!failed){
   dm_motor::Frame frame=e.special?dm_motor::special_frame(2,uint8_t(e.special)):dm_motor::mit_frame(2,e.sequence?targets.at(e.sequence):dm_motor::Command{},pars.motor.mapping);
   double full=0.;if(e.sequence){const auto d=dm_motor::decode_mit(frame,pars.motor.mapping);const auto& p=packets.at(e.driver);full=d.kp*(d.p-p.native)+d.kd*(d.v-p.sample.velocity)+d.t;if(std::abs(full)>.8)fail(now,"send_full_native");}
   if(recorded)require(hex(frame)==e.frame,"actual emitted B bytes mismatch");
   require(sends.emplace(e.order,frame).second,"duplicate send index");++send_count;tx<<e.time<<','<<e.sequence<<','<<e.special<<','<<full<<','<<hex(frame)<<'\n';
  }else if(e.kind==8&&!recorded&&!failed){
   // Application event immediately follows its copied send in insertion order.
   const auto frame=sends.at(e.order-1);motor.receive(frame,now-epoch);
   if(e.special==253){held={};if(disabled_at<0)disabled_at=now;}
   else if(!e.special)held=dm_motor::decode_mit(frame,pars.motor.mapping);
  }
  ++index;
 }
 require(!recorded||controls==conf["controller_pairs"].as<uint64_t>(),"all recorded controls checked");
 if(!recorded&&!failed){require(index==ev.size()&&disabled_at>0&&now-disabled_at>=2.&&motor.status()==0,"complete disabled tail");}
 std::ofstream result(out+"/RESULT.json");result<<std::setprecision(17)<<"{\"completed\":"<<(!failed?"true":"false")<<",\"recorded_feedback\":"<<(recorded?"true":"false")<<",\"controls\":"<<controls<<",\"sends\":"<<send_count<<",\"A_callbacks\":"<<callback_a<<",\"B_callbacks\":"<<callback_b<<",\"B_received\":"<<rx_count<<",\"max_target_error\":"<<max_error<<",\"max_common_time_error\":"<<max_common_error<<",\"speed_peak\":"<<speed_peak<<",\"travel_peak\":"<<travel_peak<<",\"torque_peak\":"<<torque_peak<<",\"max_controller_native\":"<<max_native<<",\"guard_time\":"<<fail_time<<",\"guard_reason\":"<<std::quoted(reason)<<",\"disabled_at\":"<<disabled_at<<",\"finish\":"<<now<<",\"hardware_admission\":false,\"scope\":\"conditional B model; exogenous recorded A, actual receive/callback/control/send cadence, hypothetical device delays; not full bilateral qualification\"}\n";
 std::cout<<"controls="<<controls<<" sends="<<send_count<<" completed="<<!failed<<" reason="<<reason<<" max_target_error="<<max_error<<'\n';return failed?2:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
