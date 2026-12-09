// Simulation-only three-axis world. The legacy ABI holds coupling force over
// each common 31.25 us step. The explicit passive ABI uses a discrete potential
// difference, including after disable; neither path accesses physical devices.
// No transport, filesystem writes, ROS, or physical-device access.
#include <dm_motor_control/simulation/model.hpp>
#include "coupling.hpp"
#include "onset_coupled_step.hpp"
#include <array>
#include <deque>
#include <memory>
#include <cstdio>
#include <stdexcept>
#include <algorithm>

namespace {
constexpr uint64_t grid = 31250;
constexpr double dt = 1. / 32000.;
struct Event { uint64_t tick; int axis; dm_motor::Frame frame; };
struct World {
  uint64_t origin, tick{0};
  std::array<std::unique_ptr<dm_motor::simulation::VirtualMotor>, 3> motors;
  std::deque<Event> commands, replies;
  three_motor_rig::Coupling link;
  int substeps{0};  // Zero preserves the original held-force ABI.
  double max_force_residual{0}, max_work_residual{0}, dissipated{0};
  uint64_t accepted_steps{0}, max_depth{0};
  std::array<double,3> initial_positions{};
  std::array<std::array<double,4>,3> peaks{};
  bool failed{false};
  World(const char* path, const double* origins, uint64_t start,
        double half_gap, double phase, int passive_substeps=0) : origin(start), substeps(passive_substeps) {
    if (substeps!=0 && substeps!=1 && substeps!=2 && substeps!=4)
      throw std::invalid_argument("Passive refinement must be 1, 2 or 4");
    const auto model = YAML::LoadFile(path);
    if (!std::isfinite(half_gap) || half_gap < 0 || !std::isfinite(phase) || std::abs(phase) > 1)
      throw std::invalid_argument("finite coupling gap and phase required");
    const auto shaft = model["couplings"]["ac"];
    link.stiffness = shaft["stiffness"].as<double>();
    link.damping = shaft["damping"].as<double>();
    link.half_gap = half_gap;
    link.offset = origins[0] + origins[2] - phase * half_gap;
    link.validate();
    for (int i=0;i<3;++i) {
      initial_positions[i]=origins[i];
      auto values = dm_motor::simulation::motor_model_values(model, "motor_"+std::to_string(i+1));
      values["initial_position"]=origins[i]; values["initial_velocity"]=0.;
      values["integration_step"]=dt; values["command_delay"]=.001; values["feedback_delay"]=.001;
      auto p=dm_motor::simulation::device_parameters(values);
      p.motor.id=i+1; p.motor.master=0; p.motor.mode=dm_motor::Mode::Mit;
      if (p.motor.mapping.p!=12.5 || p.motor.mapping.v!=50 || p.motor.mapping.t!=10 || !p.persistence_file.empty())
        throw std::invalid_argument("fixed codec and no persistent device state");
      motors[i]=std::make_unique<dm_motor::simulation::VirtualMotor>(p,0.);
    }
  }
  void apply() {
    while (!commands.empty() && commands.front().tick<=tick) {
      auto e=commands.front();commands.pop_front();
      for (const auto& frame:motors[e.axis]->receive(e.frame,tick*dt))
        replies.push_back({tick+32,e.axis,frame});
    }
  }
  void sample_peaks() {
    const bool active=motors[2]->status()!=0;
    for (int i=0;i<3;++i) {
      const auto& s=motors[i]->state();
      const double travel=std::abs(s.position-initial_positions[i]);
      peaks[i][0]=std::max(peaks[i][0],travel);
      peaks[i][1]=std::max(peaks[i][1],std::abs(s.velocity));
      peaks[i][2]=std::max(peaks[i][2],std::abs(s.motor_torque));
      if(active)peaks[i][3]=std::max(peaks[i][3],travel);
    }
  }
  void advance(uint64_t now) {
    if (now<origin || (now-origin)/grid<tick) throw std::invalid_argument("world clock reversal");
    const uint64_t target=(now-origin)/grid;
    while (tick<target) {
      apply();
      if (substeps) {
        std::array<dm_motor::simulation::VirtualMotor,2> pair{*motors[0],*motors[2]};
        for (int j=0;j<substeps;++j) {
          const double now=(tick+double(j)/substeps)*dt;
          const double end=(tick+double(j+1)/substeps)*dt;
          const auto r=surface_research::coupled_step(pair,link,now,end);
          max_force_residual=std::max(max_force_residual,std::abs(r.force_residual));
          max_work_residual=std::max(max_work_residual,std::abs(r.work_residual));
          dissipated+=r.dissipation;accepted_steps+=r.accepted_steps;
          max_depth=std::max(max_depth,uint64_t(r.depth));
        }
        *motors[0]=std::move(pair[0]);*motors[2]=std::move(pair[1]);
        ++tick;motors[1]->advance(tick*dt);
      } else {
        const auto& a=motors[0]->state();const auto& c=motors[2]->state();
        const auto force=link.evaluate(a.position,a.velocity,c.position,c.velocity);
        motors[0]->external_torque(force.torque1,2*dt,tick*dt);
        motors[2]->external_torque(force.torque3,2*dt,tick*dt);
        ++tick;
        for (auto& motor:motors) motor->advance(tick*dt);
      }
      sample_peaks();
    }
    apply();
  }
};
thread_local char error[256]{};
template<class F> int invoke(void* pointer,F action) noexcept {
  auto* w=static_cast<World*>(pointer);
  if (!w || w->failed) {std::snprintf(error,sizeof(error),"null or failed world");return -1;}
  try {action(*w);return 0;}
  catch(const std::exception& e){w->failed=true;std::snprintf(error,sizeof(error),"%s",e.what());return -1;}
}
}
#pragma GCC visibility push(default)
extern "C" {
const char* shared_world_error() noexcept {return error;}
void* shared_world_create(const char* model,const double* origins,uint64_t start,double gap,double phase) noexcept {
  try {if (!model || !origins) throw std::invalid_argument("model and origins required");return new World(model,origins,start,gap,phase);}
  catch(const std::exception& e){std::snprintf(error,sizeof(error),"%s",e.what());return nullptr;}
}
// Separate entry point: legacy callers cannot silently switch integrators.
void* shared_world_create_passive(const char* model,const double* origins,uint64_t start,double gap,double phase,int substeps) noexcept {
  try {
    if (!model || !origins || substeps==0) throw std::invalid_argument("Explicit passive refinement required");
    return new World(model,origins,start,gap,phase,substeps);
  } catch(const std::exception& e){std::snprintf(error,sizeof(error),"%s",e.what());return nullptr;}
}
int shared_world_coupling_stats(void* pointer,double* out) noexcept {
  return invoke(pointer,[&](World& w){
    if (!out || !w.substeps) throw std::invalid_argument("Passive world statistics required");
    const double values[]={double(w.substeps),w.max_force_residual,w.max_work_residual,
      w.dissipated,double(w.accepted_steps),double(w.max_depth)};
    std::copy(std::begin(values),std::end(values),out);
  });
}
int shared_world_peaks(void* pointer,double* out) noexcept {
  return invoke(pointer,[&](World& w){
    if (!out) throw std::invalid_argument("Peak output required");
    for(int i=0;i<3;++i)std::copy(w.peaks[i].begin(),w.peaks[i].end(),out+4*i);
  });
}
int shared_world_receive(void* pointer,uint32_t id,const uint8_t* data,uint64_t now) noexcept {
  return invoke(pointer,[&](World& w){
    if (!data || id>0x7ff || now<w.origin || (now-w.origin)/grid<w.tick) throw std::invalid_argument("frame/time domain");
    int axis=(id==0x7ff ? data[0] : id&255)-1;
    if (axis<0 || axis>2) return;
    dm_motor::Frame f;f.id=id;f.length=8;std::copy(data,data+8,f.data.begin());
    uint64_t due=(now-w.origin+1000000+grid-1)/grid;
    if (!w.commands.empty() && due<w.commands.back().tick) throw std::invalid_argument("command chronology");
    w.commands.push_back({due,axis,f});
  });
}
int shared_world_advance(void* pointer,uint64_t now) noexcept {return invoke(pointer,[&](World& w){w.advance(now);});}
int shared_world_pop(void* pointer,uint32_t* id,uint8_t* data) noexcept {
  int found=0;
  int rc=invoke(pointer,[&](World& w){
    if (!id || !data) throw std::invalid_argument("reply output required");
    if (w.replies.empty() || w.replies.front().tick>w.tick) return;
    auto e=w.replies.front();w.replies.pop_front();*id=e.frame.id;std::copy(e.frame.data.begin(),e.frame.data.end(),data);found=1;
  });
  return rc<0 ? rc : found;
}
int shared_world_state(void* pointer,int axis,double* out,uint64_t* flags) noexcept {
  return invoke(pointer,[&](World& w){
    if (axis<1 || axis>3 || !out || !flags) throw std::invalid_argument("axis/state output required");
    const auto& m=*w.motors[axis-1];const auto& s=m.state();
    const auto& a=w.motors[0]->state();const auto& c=w.motors[2]->state();
    const auto force=w.link.evaluate(a.position,a.velocity,c.position,c.velocity);
    const double values[]={m.time(),s.position,m.encoder_position(),s.velocity,s.motor_torque,s.external_torque,
      s.gravity_torque,s.friction_torque,s.contact_torque,s.net_torque,s.load_torque,s.mechanical_energy,
      s.rotor_temperature,s.mos_temperature,m.voltage(),m.external_remaining(),s.bristle_displacement,
      s.bristle_energy,s.total_storage,force.torque1,force.energy,force.dissipation};
    std::copy(std::begin(values),std::end(values),out);
    flags[0]=m.status();flags[1]=m.commands();flags[2]=s.integration_steps;
  });
}
void shared_world_destroy(void* pointer) noexcept {delete static_cast<World*>(pointer);}
}
#pragma GCC visibility pop
