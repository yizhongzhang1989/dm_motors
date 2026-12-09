// Exact private allocator and wire codec: nearest error is measured relative
// to the UNSHIFTED nominal FF, while the original full native estimate remains.
#include "ordinary_k20_cp82d32_26_profile.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace dm_motor_bilateral_control;
void near(double a,double b){assert(std::abs(a-b)<2e-12);}
template<class F>void rejects(F f){bool bad=false;try{f();}catch(const std::exception&){bad=true;}assert(bad);}
dm_motor::Frame wire(const dm_motor::Command&c,const AxisLimits&a){
  const dm_motor::Command n{a.direction*(c.p-a.offset),a.direction*c.v,c.kp,c.kd,a.direction*c.t};
  dm_motor::validate_command(n,a.mapping,a.command);return dm_motor::mit_frame(1,n,a.mapping);
}
Settings selected(double k){Settings s;s.control_mode=ControlMode::DifferentialTorque;s.stiffness=k;
 s.local_damping=.65;s.coupling_damping=.3;s.friction_compensation_fraction=0.;
 s.research_cross_velocity_only=true;s.research_range_nearest=true;s.nearest_feedforward=true;return s;}
int main(int argc,char**argv){
 assert(argc==2);unsigned pairs=0,axes=0,negative=0;double largest=0.;
 const std::array<std::array<double,2>,5> velocities{{{{0.,0.}},{{.02,.02}},{{-.02,-.02}},{{.1,-.1}},{{-.1,.1}}}};
 for(double k:{20.,500.})for(int direction:{-1,1})for(int da:{-1,1})for(int db:{-1,1})
 for(double error:{-.1,-.01,-.0003814755,0.,.0003814755,.01,.1})for(const auto v:velocities)
 for(double recovery:{0.,.25,1.})for(double cap:{.05,10.}){
  auto s=selected(k);s.direction=direction;s.validate();auto old=s;old.research_range_nearest=false;old.nearest_feedforward=false;old.validate();
  std::array<Sample,2> samples{{{1.,error,v[0],0.,1},{1.,0.,v[1],0.,1}}};
  std::array<AxisLimits,2> limits{};limits[0].direction=da;limits[1].direction=db;
  for(auto&l:limits)l.command.t=cap;
  const auto desired=shared_reference_targets(samples,{0.,0.},s);
  const auto o=symmetric_targets(desired,samples,limits,s,recovery);
  const auto b=symmetric_targets(desired,samples,limits,old,recovery);
  near(o.gain_scale,b.gain_scale);near(o.coupling_scale,b.coupling_scale);
  for(size_t i=0;i<2;++i){
   const auto c=dm_motor::decode_mit(wire(o.targets[i],limits[i]),limits[i].mapping);
   const auto d=dm_motor::decode_mit(wire(b.targets[i],limits[i]),limits[i].mapping);
   const double bin=2*limits[i].mapping.t/4095.,sign=limits[i].direction;
   const double unshifted=o.friction_torque[i]+o.disturbance_torque[i]+o.quantization_torque[i]+o.coupling_torque[i];
   near(unshifted,b.targets[i].t);near(o.targets[i].t-unshifted,sign*bin/2);
   const double residual=c.t-sign*unshifted;largest=std::max(largest,std::abs(residual));
   assert(std::abs(residual)<=bin/2+2e-12);assert(d.t-sign*b.targets[i].t<=2e-12 && d.t-sign*b.targets[i].t>=-bin-2e-12);
   near(c.p,d.p);near(c.v,d.v);near(c.kp,d.kp);near(c.kd,d.kd);
   near(o.quantization_torque[i],c.kd*(desired[i].v-sign*c.v));near(o.coupling_torque[i],b.coupling_torque[i]);
   near(o.estimated_torque[i],sign*(c.kd*(c.v-sign*samples[i].velocity)+c.t));
   assert(std::abs(c.t)<=cap+1e-12);++axes;
  }++pairs;
 }
 for(double k:{20.,500.}){
  const auto good=selected(k);auto s=good;
  s.nearest_feedforward=false;rejects([&]{s.validate();});++negative;s=good;
  s.research_cross_velocity_only=false;rejects([&]{s.validate();});++negative;s=good;
  s.research_range_nearest=false;rejects([&]{s.validate();});++negative;s=good;
  s.stiffness=100.;rejects([&]{s.validate();});++negative;s=good;
  s.local_damping=.66;rejects([&]{s.validate();});++negative;s=good;
  s.coupling_damping=.31;rejects([&]{s.validate();});++negative;s=good;
  s.max_torque=.8;rejects([&]{s.validate();});++negative;s=good;
  s.friction_compensation_enabled=true;rejects([&]{s.validate();});++negative;s=good;
  s.friction_compensation_fraction=.1;rejects([&]{s.validate();});++negative;s=good;
  s.extra_viscous[0]=.1;s.extra_viscous_velocity_limit=.2;rejects([&]{s.validate();});++negative;s=good;
  s.research_native_dc015=true;rejects([&]{s.validate();});++negative;
  auto c=YAML::LoadFile(argv[1]);c["progress_assist_mode"]=31;c["nearest_feedforward"]=true;
  c["stiffness"]=k;c["spring_high_frequency_ratio"]=k==20.?1.75:.1;c["spring_transition_time"]=.5;
  ordinary_k20_c26::read_selection(c);ordinary_k20_c26::validate_settings(good);
  for(const auto field:{"spring_high_frequency_ratio","spring_transition_time","local_damping","coupling_damping"}){
   auto bad=YAML::Clone(c);bad[field]=c[field].as<double>()+.001;rejects([&]{ordinary_k20_c26::read_selection(bad);});++negative;
  }
  for(const auto field:{"nearest_feedforward","zero_start_spring"}){
   auto bad=YAML::Clone(c);bad[field]=false;rejects([&]{ordinary_k20_c26::read_selection(bad);});++negative;
  }
  auto bad=YAML::Clone(c);bad["progress_assist_mode"]=30;rejects([&]{ordinary_k20_c26::read_selection(bad);});++negative;
 }
 std::cout<<pairs<<" paired allocator cases, "<<axes<<" encoded axes, "<<negative<<" rejected core/profile configurations; maximum nearest residual "<<largest<<" Nm\n";
}
