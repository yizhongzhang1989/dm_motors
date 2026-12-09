// Independent diagnostic harness using the actual Physics, FeedbackDynamics,
// FeedbackPairs, PeerVelocityFilter and SpringResponse implementations.
// Affine biases, dry friction, quantization, tanh and brake activation excluded.
#include <dm_motor_control/simulation/physics.hpp>
#include <dm_motor_control/simulation/feedback.hpp>
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <dm_motor_bilateral_control/spring_response.hpp>
#include "zero_start_spring.hpp"
#include <yaml-cpp/yaml.h>
#include <array>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
using namespace dm_motor::simulation;
using namespace dm_motor_bilateral_control;
int main(int argc,char**argv){
 if(argc!=4)throw std::invalid_argument("case,input,output required");
 const auto c=YAML::LoadFile(argv[1]),m=YAML::LoadFile(c["models"].as<std::string>());
 constexpr double dt=1./32000.;const double k=c["stiffness"].as<double>(),jd=c["inertia_factor"].as<double>(),dc=c["c_d"].as<double>();
 const double ks=c["shaft_engaged"].as<bool>()?m["couplings"]["ac"]["stiffness"].as<double>():0.,ds=c["shaft_engaged"].as<bool>()?m["couplings"]["ac"]["damping"].as<double>():0.,contact=c["contact_stiffness"].as<double>();
 std::array<std::unique_ptr<JointPhysics>,3> motors;std::array<std::unique_ptr<FeedbackDynamics>,3> sensing;
 for(int a=0;a<3;++a){
  auto node=YAML::Clone(m["defaults"]["parameters"]);for(const auto& item:m["motors"]["motor_"+std::to_string(a+1)]["parameters"])node[item.first.as<std::string>()]=item.second;
  PhysicsParameters p=read_physics_parameters([&](const char* name,auto fallback){auto value=node[name];return value?value.as<decltype(fallback)>():fallback;});
  if(a!=1)p.inertia*=jd;
  p.friction_model="viscous";p.coulomb_friction=p.static_friction=p.viscous_saturation_velocity=0.;p.initial_position=p.initial_velocity=0.;
  p.lower_limit=-1e6;p.upper_limit=1e6;motors[a]=std::make_unique<JointPhysics>(p);
  FeedbackParameters f;f.velocity_time_constant=node["velocity_time_constant"].as<double>();f.velocity_delay=node["velocity_delay"].as<double>();f.feedback_velocity_source=node["feedback_velocity_source"].as<std::string>();f.feedback_velocity_time_constant=node["feedback_velocity_time_constant"].as<double>();f.feedback_velocity_delay=node["feedback_velocity_delay"].as<double>();f.feedback_torque_time_constant=node["feedback_torque_time_constant"].as<double>();f.feedback_torque_delay=node["feedback_torque_delay"].as<double>();sensing[a]=std::make_unique<FeedbackDynamics>(f,0.,0.);
 }
 Settings settings;settings.stiffness=k;settings.local_damping=c["local"].as<double>();settings.coupling_damping=c["coupling"].as<double>();settings.control_mode=ControlMode::DifferentialTorque;settings.research_overrun_range=true;settings.research_margin_064=true;settings.research_slave_overrun_brake=true;settings.friction_compensation_fraction=0.;settings.validate();
 const double kd=settings.local_damping+2*settings.coupling_damping;auto response=SpringResponse::selected_overrun_range(k);
 FeedbackPairs pairs;std::array<PeerVelocityFilter,2> peer;std::array<Sample,2> latest{};std::array<bool,2> seen{};std::array<double,2> pending{},applied{},filtered{};
 struct Delivery{int tick;int axis;Sample sample;};std::deque<Delivery> deliveries;
 std::ifstream input(argv[2]);std::ofstream output(argv[3]);output<<std::setprecision(17);if(!input||!output)throw std::runtime_error("File unavailable");
 output<<"tick,qA,qB,qC,vA,vB,vC,tA,tB,tC,internalA,internalB,internalC,reportedA,reportedB,peerA,peerB,memory,error,pendingA,pendingB,appliedA,appliedB\n";
 int tick=0,read_tick;double ua,ub,uc;
 while(input>>read_tick>>ua>>ub>>uc){
  if(read_tick!=tick)throw std::runtime_error("Input must be consecutive32kHz");const double now=tick*dt;
  if(tick%64==0)applied[1]=pending[1];
  if(tick%64==32)applied[0]=pending[0];
  for(int a=0;a<2;++a)if(tick%64==(a==0?32:0))deliveries.push_back({tick+32,a,{(tick+32)*dt,motors[a]->state().position,sensing[a]->velocity(now),0.,static_cast<uint64_t>(tick+1)}});
  while(!deliveries.empty()&&deliveries.front().tick==tick){auto x=deliveries.front();deliveries.pop_front();latest[x.axis]=x.sample;seen[x.axis]=true;pairs.push(x.axis,x.sample);}
  if(tick%64==0&&seen[0]&&seen[1]){
   auto common=pairs.common_time_positions(now,.02,.008);
   if(common){
    auto reference=latest;for(int a=0;a<2;++a){filtered[a]=peer[a].update(latest[a].velocity,latest[a].time);reference[a].velocity=filtered[a];}
    auto desired=shared_reference_targets(reference,{0.,0.},settings);desired=surface_research::zero_start_reference(response,desired,*common,settings);
    const double error=(common->position[0]-desired[0].p)-(common->position[1]-desired[1].p),force=-k*error;
    pending[0]=kd*desired[0].v+force;pending[1]=kd*desired[1].v-force;
   }
  }
  output<<tick;for(const auto&motor:motors)output<<','<<motor->state().position;for(const auto&motor:motors)output<<','<<motor->state().velocity;for(const auto&motor:motors)output<<','<<motor->state().motor_torque;for(const auto&sensor:sensing)output<<','<<sensor->internal_velocity();for(int a=0;a<2;++a)output<<','<<sensing[a]->velocity(now);for(double v:filtered)output<<','<<v;output<<','<<response.filtered()<<','<<response.input();for(double v:pending)output<<','<<v;for(double v:applied)output<<','<<v;output<<'\n';
  const double shaft=-ks*(motors[0]->state().position+motors[2]->state().position)-ds*(motors[0]->state().velocity+motors[2]->state().velocity);
  const std::array<double,3> ext{{shaft+ua,ub-contact*motors[1]->state().position,shaft+uc}};
  for(int a=0;a<3;++a){double torque=(a<2?applied[a]:0.)-(a<2?kd:dc)*sensing[a]->internal_velocity();motors[a]->step(dt,torque,ext[a],true);sensing[a]->advance(dt,(tick+1)*dt,motors[a]->state().velocity,motors[a]->state().motor_torque);if(std::abs(motors[a]->state().position)>.001||std::abs(motors[a]->state().velocity)>.1||std::abs(motors[a]->state().motor_torque)>.01)throw std::runtime_error("Diagnostic left predeclared small-signal domain");}
  ++tick;
 }
 if(!input.eof()||tick==0||!output)throw std::runtime_error("Incomplete diagnostic stream");std::cout<<tick<<" actual primitive steps completed\n";
}
