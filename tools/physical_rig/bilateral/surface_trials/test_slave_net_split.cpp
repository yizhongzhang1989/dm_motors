#include "slave_net_split.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;
void near(double a,double b){assert(std::abs(a-b)<1e-11);}
template<class F> void rejects(F f){bool bad=false;try{f();}catch(const std::exception&){bad=true;}assert(bad);}
Settings settings(double k){Settings s;s.friction_compensation_fraction=0.;s.control_mode=ControlMode::DifferentialTorque;s.direction=1;s.stiffness=k;s.local_damping=.5;s.coupling_damping=.25;s.research_overrun_range=true;s.research_margin_064=true;s.research_slave_overrun_brake=true;s.max_torque=0.;s.validate();return s;}
int main(){
 size_t comparisons=0,constant=0,chatter=0;
 std::array<AxisLimits,2> limits{};limits[0].mapping.v=limits[1].mapping.v=50.;
 for(double k:{20.,20.25,35.,50.,75.,100.,200.,300.,500.,750.,999.5,1000.}){
  const auto s=settings(k);auto master=SpringResponse::selected_overrun_range(k),slave=master,base=master,net=master;slave.select_net_unloading_memory(true);net.select_net_unloading_memory(true);
  for(int n=0;n<20000;++n){
   double time=n*.002,e=.003*std::sin(n*.017)+.0001*std::cos(n*.071);
   double va=.25*std::sin(n*.023),vb=.3*std::cos(n*.031);
   std::array<Sample,2> samples{{{time,1.2+e,va-50/4095.,0.,1},{time,-334.3,vb-50/4095.,0.,1}}};
   auto ref=samples;ref[0].velocity=va;ref[1].velocity=vb;auto desired=shared_reference_targets(ref,{1.2,-334.3},s);
   CommonTimePositions p;p.time=time;p.position={samples[0].position,samples[1].position};
   auto split=surface_research::slave_net_split_reference(master,slave,desired,p,s);
   auto before=surface_research::zero_start_reference(base,desired,p,s),unload=surface_research::zero_start_reference(net,desired,p,s);
   auto actual=symmetric_targets(split,samples,limits,s,1.,{},p),a=symmetric_targets(before,samples,limits,s,1.,{},p),b=symmetric_targets(unload,samples,limits,s,1.,{},p);
   assert(actual.coupling_scale==1.);near(actual.targets[0].t,a.targets[0].t);near(actual.targets[1].t,b.targets[1].t);assert(master.output()==base.output()&&slave.output()==net.output());
   for(size_t axis=0;axis<2;++axis){auto expected=axis==0?a.targets[axis]:b.targets[axis];auto got=actual.targets[axis];assert(got.p==expected.p&&got.v==expected.v&&got.kp==0&&got.kd==1.);auto ga=dm_motor::mit_frame(axis+1,got,limits[axis].mapping),gb=dm_motor::mit_frame(axis+1,expected,limits[axis].mapping);assert(ga.data==gb.data);}
   ++comparisons;
  }
  master.reset();slave.reset();base.reset();net.reset();
  std::array<dm_motor::Command,2> desired{};CommonTimePositions p;p.time=0;p.position={0.,0.};surface_research::slave_net_split_reference(master,slave,desired,p,s);
  for(int i=1;i<=1800;++i){p.time=i*.01;p.position={.001,0.};auto v=surface_research::slave_net_split_reference(master,slave,desired,p,s);assert(v[0].t==0.);near(master.output(),slave.output());}
  assert(std::abs(master.output()-.001)<1e-8);++constant;
 }
 for(double k:{20.,100.,200.,500.,1000.})for(double mean:{-.001,0.,.001})for(bool alternating:{false,true}){
  auto s=settings(k);auto master=SpringResponse::selected_overrun_range(k),slave=master;slave.select_net_unloading_memory(true);std::array<dm_motor::Command,2> desired{};CommonTimePositions p;p.time=0;p.position={0.,0.};surface_research::slave_net_split_reference(master,slave,desired,p,s);
  for(int i=1;i<=20000;++i){double noise=alternating?(i%2?1.:-1.):.6*std::sin(i*.731)+.4*std::sin(i*.137);p.time=i*.002;p.position={mean+noise*(25./65535.)/2,0.};auto v=surface_research::slave_net_split_reference(master,slave,desired,p,s);assert(v[0].t==0.&&master.output()==slave.output());}++chatter;
 }
 auto s=settings(1000.);auto master=SpringResponse::selected_overrun_range(1000.),slave=master;std::array<dm_motor::Command,2> desired{};CommonTimePositions p;p.time=0;p.position={0.,0.};rejects([&]{surface_research::slave_net_split_reference(master,slave,desired,p,s);});slave.select_net_unloading_memory(true);
 surface_research::slave_net_split_reference(master,slave,desired,p,s);auto ma=master,sl=slave;
 p.time=.021;rejects([&]{surface_research::slave_net_split_reference(master,slave,desired,p,s);});assert(master.time()==ma.time()&&slave.time()==sl.time());
 p.time=.002;p.position={std::numeric_limits<double>::quiet_NaN(),0.};rejects([&]{surface_research::slave_net_split_reference(master,slave,desired,p,s);});assert(master.time()==ma.time()&&slave.time()==sl.time());
 p.position={0.,0.};desired[0].t=std::numeric_limits<double>::infinity();rejects([&]{surface_research::slave_net_split_reference(master,slave,desired,p,s);});assert(master.time()==ma.time()&&slave.time()==sl.time()&&master.output()==ma.output()&&slave.output()==sl.output());
 std::cout<<comparisons<<" actual core and paired codec comparisons; "<<constant<<" constant shapes; "<<chatter<<" exact chatter cases; invalid selectors/times/values preserve both states\n";
}
