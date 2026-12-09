// Finite B startup mechanical screen, using the actual device/physics/codec.
// It does not model ROS scheduling or prove hardware startup ordering.
#include <dm_motor_control/simulation/model.hpp>
#include "plan.hpp"
#include <array>
#include <algorithm>
#include <cmath>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
using dm_motor::simulation::VirtualMotor;
using dm_motor::simulation::DeviceParameters;
using Tick=long long;
constexpr double dt=1./32000.;
constexpr Tick period=64,latency=32,fc_tick=64,arm_tick=128;
constexpr Tick go_tick=arm_tick+3200,planned_end_tick=go_tick+38400,tail_ticks=67200;
struct Pending {Tick due;std::string kind;dm_motor::Frame frame;};
std::string hex(const dm_motor::Frame& f) {
 const char* digits="0123456789abcdef";std::string s;
 for(auto b:f.data){s+=digits[b>>4];s+=digits[b&15];}return s;
}
int main(int argc,char** argv) {
 try {
  if(argc!=8)throw std::invalid_argument("MODELS PLAN TRACE stop_ms hold|neutral initial_velocity cut_tick");
  const Tick end_tick=std::stoll(argv[7]);
  if(end_tick<fc_tick+latency||end_tick>planned_end_tick)throw std::invalid_argument("Cut must be at/afterFCapplication and beforeplannedend");
  const int stop_ms=std::stoi(argv[4]);const std::string mode=argv[5];const double initial_v=std::stod(argv[6]);
  if(!((stop_ms==2&&mode=="hold")||(stop_ms==20&&mode=="neutral")||(stop_ms==190&&mode=="neutral"))||
     !std::isfinite(initial_v)||std::abs(initial_v)>100./4095.+1e-12)throw std::invalid_argument("Unselected stop/initial velocity");
  const auto yaml=YAML::LoadFile(argv[1]);std::ifstream input(argv[2]);if(!input)throw std::runtime_error("Missing plan");
  const auto plan=rig_plan::parse(input);if(plan.axes.size()!=1||plan.axes.begin()->first!=2||plan.duration!=1.2)throw std::invalid_argument("B only1.2s");
  const auto& knots=plan.axes.begin()->second;
  const std::array<double,3> times{0.,.002,1.2};const std::array<unsigned,3> codes{2047,2050,2047};
  if(knots.size()!=3)throw std::invalid_argument("Exact3knots required");
  std::array<DeviceParameters,3> pars;
  for(size_t a=0;a<3;++a){
   pars[a]=dm_motor::simulation::device_parameters(dm_motor::simulation::motor_model_values(yaml,"motor_"+std::to_string(a+1)));
   auto& p=pars[a];p.motor.id=a+1;p.motor.master=0;p.motor.mode=dm_motor::Mode::Mit;p.integration_step=dt;
   if(!p.persistence_file.empty()||p.command_delay!=.001||p.feedback_delay!=.001||p.physics.initial_position!=0||p.physics.initial_velocity!=0||
      p.physics.gravity_torque!=0||p.physics.joint_stiffness!=0||p.physics.load_torque!=0||p.motor.mapping.p!=12.5||p.motor.mapping.v!=50||p.motor.mapping.t!=10)
    throw std::invalid_argument("Unselected model mapping/load/delay/initial state");
   if(a==1)p.physics.initial_velocity=initial_v;
  }
  for(size_t i=0;i<3;++i){
   const auto& r=knots[i];const double ff=i==1?2050.5*20/4095-10:0.;
   if(r.time!=times[i]||r.target.position!=0||r.target.velocity!=0||r.target.kp!=0||r.target.kd!=819.5*5/4095||r.target.torque!=ff)
    throw std::invalid_argument("Stationary input changed");
   auto f=dm_motor::mit_frame(2,{r.target.position,r.target.velocity,r.target.kp,r.target.kd,r.target.torque},pars[1].motor.mapping);
   auto c=dm_motor::decode_mit(f,pars[1].motor.mapping);unsigned code=((f.data[6]&15u)<<8)|f.data[7];
   if(code!=codes[i]||c.kp!=0||c.kd!=1||std::abs(c.v+50./4095.)>1e-12||std::abs(c.kd*c.v+c.t-(int(codes[i])-2050)*20./4095.)>1e-12)
    throw std::runtime_error("Actual codec disagrees with prospective net torque");
  }
  std::array<VirtualMotor,3> motors{VirtualMotor(pars[0]),VirtualMotor(pars[1]),VirtualMotor(pars[2])};
  auto neutral=dm_motor::mit_frame(2,{},pars[1].motor.mapping);
  auto fc=dm_motor::special_frame(2,0xfc),fd=dm_motor::special_frame(2,0xfd);
  std::deque<Pending> pending;dm_motor::Command applied{};bool enabled=false;Tick fd_applied=-1;
  const Tick fd_sent=end_tick+stop_ms*32,finish=fd_sent+latency+tail_ticks;
  std::ofstream trace(argv[3]),events(std::string(argv[3])+".events.csv");if(!trace||!events)throw std::runtime_error("Cannot create trace");
  trace<<std::setprecision(17);events<<std::setprecision(17);
  trace<<"time,q,v,torque,status,reported_q,reported_v,reported_t,full_native_truth,contact_torque,contact_penetration\n";
  events<<"time,kind,command_hex,feedback_hex\n";
  double peak_v=std::abs(initial_v),peak_q=0,peak_t=0,peak_reported_v=0,peak_reported_t=0,peak_native=0,peak_contact=0,peak_penetration=0;
  double active_min=0,active_max=0,active_peak_v=0;bool active_sample=false;dm_motor::Feedback feedback{};unsigned packets=0;
  auto queue=[&](Tick t,const char* kind,const dm_motor::Frame& f){pending.push_back({t+latency,kind,f});};
  for(Tick tick=0;tick<=finish;++tick){
   if(tick==0)queue(tick,"initial_neutral",neutral);
   if(tick==fc_tick)queue(tick,"enable",fc);
   if(tick>=arm_tick&&tick<end_tick&&(tick-arm_tick)%period==0){
    auto target=plan.sample(2,tick<go_tick?0.:(tick-go_tick)*dt);
    queue(tick,tick<go_tick?"arm":"active",dm_motor::mit_frame(2,{target.position,target.velocity,target.kp,target.kd,target.torque},pars[1].motor.mapping));
   }
   if(mode=="neutral"&&tick>=end_tick&&tick<fd_sent&&(tick-end_tick)%period==0)queue(tick,"stop_neutral",neutral);
   if(tick==fd_sent)queue(tick,"disable",fd);
   if(tick>fd_sent+latency&&tick%period==0&&tick+latency<=finish)queue(tick,"query",dm_motor::query_frame(2));
   while(!pending.empty()&&pending.front().due==tick){
    auto p=pending.front();pending.pop_front();auto replies=motors[1].receive(p.frame,tick*dt);if(replies.size()!=1)throw std::runtime_error("Missing device reply");
    if(p.kind=="enable")enabled=true;
    else if(p.kind=="disable"){enabled=false;applied={};fd_applied=tick;}
    else if(p.kind!="query")applied=dm_motor::decode_mit(p.frame,pars[1].motor.mapping);
    auto f=dm_motor::decode_feedback(replies[0],2,0,pars[1].motor.mapping);if(!f)throw std::runtime_error("Invalid compact reply");feedback=*f;++packets;
    peak_reported_v=std::max(peak_reported_v,std::abs(feedback.v));peak_reported_t=std::max(peak_reported_t,std::abs(feedback.t));
    events<<tick*dt<<','<<p.kind<<','<<hex(p.frame)<<','<<hex(replies[0])<<'\n';
   }
   const auto& state=motors[1].state();const double native=enabled?applied.kp*(applied.p-state.position)+applied.kd*(applied.v-state.velocity)+applied.t:0.;
   if(!std::isfinite(state.position)||!std::isfinite(state.velocity)||!std::isfinite(state.motor_torque)||!std::isfinite(native))throw std::runtime_error("Nonfinite physical state");
   peak_v=std::max(peak_v,std::abs(state.velocity));peak_q=std::max(peak_q,std::abs(state.position));peak_t=std::max(peak_t,std::abs(state.motor_torque));peak_native=std::max(peak_native,std::abs(native));
   const double penetration=std::max({0.,pars[1].physics.lower_limit-state.position,state.position-pars[1].physics.upper_limit});
   const double contact=std::abs(state.contact_torque);
   peak_contact=std::max(peak_contact,contact);peak_penetration=std::max(peak_penetration,penetration);
   if(tick>=go_tick+6400&&tick<end_tick){if(!active_sample){active_min=active_max=state.position;active_sample=true;}active_min=std::min(active_min,state.position);active_max=std::max(active_max,state.position);active_peak_v=std::max(active_peak_v,std::abs(state.velocity));}
   if(tick%32==0||tick==finish)trace<<tick*dt<<','<<state.position<<','<<state.velocity<<','<<state.motor_torque<<','<<unsigned(motors[1].status())<<','<<feedback.p<<','<<feedback.v<<','<<feedback.t<<','<<native<<','<<contact<<','<<penetration<<'\n';
   if(motors[0].commands()!=0||motors[2].commands()!=0||motors[0].status()!=0||motors[2].status()!=0)throw std::runtime_error("Inactive axis changed");
   if(tick!=finish)for(auto& motor:motors)motor.advance((tick+1)*dt);
  }
  if(fd_applied!=fd_sent+latency||enabled||motors[1].status()!=0)throw std::runtime_error("Finite disable not applied");
  const bool physical=peak_v<.5&&peak_q<.20&&peak_t<.8&&peak_native<.8&&peak_reported_v<.5&&peak_reported_t<.8&&peak_penetration==0;
  std::cout<<std::setprecision(17)<<"{\"completed\":true,\"physical_passed\":"<<(physical?"true":"false")
   <<",\"peak_true_speed\":"<<peak_v<<",\"peak_true_travel\":"<<peak_q<<",\"peak_true_torque\":"<<peak_t
   <<",\"peak_native_truth\":"<<peak_native<<",\"peak_reported_speed\":"<<peak_reported_v<<",\"peak_reported_torque\":"<<peak_reported_t
   <<",\"peak_contact_torque\":"<<peak_contact<<",\"peak_penetration\":"<<peak_penetration
   <<",\"late_active_span\":"<<(active_max-active_min)<<",\"late_active_speed\":"<<active_peak_v
   <<",\"final_velocity\":"<<motors[1].state().velocity<<",\"post_fd_tail\":"<<(finish-fd_applied)*dt
   <<",\"cut_tick\":"<<end_tick<<",\"late_active_observed\":"<<(active_sample?"true":"false")
   <<",\"packets\":"<<packets<<",\"full_steps\":"<<(finish+1)<<",\"inactive_axes_untouched\":true,\"hardware_admission\":false}\n";
  return physical?0:2;
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
