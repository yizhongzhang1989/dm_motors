#include <dm_motor_bilateral_control/bilateral.hpp>
#include <dm_motor_bilateral_control/slave_overrun_position_gate.hpp>
#include <cassert>
#include <fstream>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;

void near(double a, double b) {assert(std::abs(a-b) < 1e-11);}
template<class F> void rejects(F f) {
  bool bad=false;try {f();}catch(const std::invalid_argument&) {bad=true;}assert(bad);
}
double encoded_ff(double value) {
  dm_motor::Command cmd{0.,0.,0.,0.,value};dm_motor::Mapping map;
  return dm_motor::decode_mit(dm_motor::mit_frame(1,cmd,map),map).t;
}
int main(int argc, char **argv) {
  const double qb=25./65535, vb_bin=100./4095;
  size_t laws=0, cases=0;
  for (int dir:{-1,1}) for (double va:{-.4,0.,.4}) for (double vb:{-.4,0.,.4})
  for (double error:{-3*qb,-2*qb,-1.5*qb,-qb,0.,qb,1.5*qb,2*qb,3*qb}) {
    double gate=slave_overrun_position_gate(error,vb,dir,qb);
    double brake=slave_overrun_brake(va,vb,dir,vb_bin);
    double total=slave_overrun_position_brake(va,vb,dir,vb_bin,error,qb);
    assert(gate>=0 && gate<=1 && total*vb<=0 && std::abs(total)<=.2);
    near(total,(1+gate)*brake);
    near(total,-slave_overrun_position_brake(-va,-vb,dir,vb_bin,-error,qb));
    near(total,-slave_overrun_position_brake(va,-vb,-dir,vb_bin,error,qb));
    if (vb==0 || error*vb*dir>=0 || std::abs(error)<=qb) near(gate,0.);
    if (error*vb*dir<0 && std::abs(error)>=2*qb) near(gate,1.);
    if (error*vb*dir<0 && std::abs(error)==1.5*qb) near(gate,.5);
    ++laws;
    for (double k:{20.,100.,500.,1000.}) for (int da:{-1,1}) for (int db:{-1,1})
    for (double recovery:{0.,.25,1.}) for (double budget:{0.,.3}) {
      Settings s;s.control_mode=ControlMode::DifferentialTorque;s.direction=dir;
      s.stiffness=k;s.local_damping=.5;s.coupling_damping=.25;
      s.friction_compensation_fraction=0.;s.research_overrun_range=true;
      s.research_margin_064=true;s.research_slave_overrun_brake=true;s.max_torque=budget;
      std::array<AxisLimits,2> limits{};limits[0].direction=da;limits[1].direction=db;
      limits[0].mapping.v=limits[1].mapping.v=50.;
      std::array<Sample,2> samples{{{1.,.001,va-da*vb_bin/2,0.,1},
                                  {1.,0.,vb-db*vb_bin/2,0.,1}}};
      auto reference=samples;reference[0].velocity=va;reference[1].velocity=vb;
      auto desired=shared_reference_targets(reference,{0.,0.},s);
      CommonTimePositions positions;positions.time=1.;positions.position={.001,0.};
      auto old=symmetric_targets(desired,samples,limits,s,recovery,{},positions);
      s.research_slave_overrun_position_gate=true;s.validate();
      // The supplied raw error intentionally differs from the spring error.
      // This catches accidental use of the already-shaped desired positions.
      auto out=symmetric_targets(desired,samples,limits,s,recovery,{},positions,error);
      near(out.slave_overrun_brake_torque,recovery*total);
      near(out.raw_torque[0],old.raw_torque[0]);
      near(out.raw_torque[1]-old.raw_torque[1],gate*brake);
      if (budget==0) {
        near(out.targets[0].t,old.targets[0].t);near(out.targets[0].v,old.targets[0].v);
        near(out.targets[1].t-old.targets[1].t,recovery*gate*brake);
        assert((out.estimated_torque[1]-old.estimated_torque[1])*vb<=1e-11);
      }
      for (size_t a=0;a<2;++a) {
        const auto&t=out.targets[a];const auto&l=limits[a];
        assert(t.kp==0);near(t.kd,out.gain_scale);
        auto d=dm_motor::decode_mit(dm_motor::mit_frame(1,
          {l.direction*(t.p-l.offset),l.direction*t.v,t.kp,t.kd,l.direction*t.t},l.mapping),l.mapping);
        near(out.estimated_torque[a],l.direction*(d.kd*(d.v-l.direction*samples[a].velocity)+d.t));
        if (budget>0) assert(std::abs(out.estimated_torque[a])<=budget+1e-9);
      }
      ++cases;
    }
  }
  const double nan=std::numeric_limits<double>::quiet_NaN(), inf=std::numeric_limits<double>::infinity();
  for(double bad:{nan,inf,-inf}) {
    rejects([&]{slave_overrun_position_gate(bad,0.,1,qb);});
    rejects([&]{slave_overrun_position_gate(0.,bad,1,qb);});
    rejects([&]{slave_overrun_position_gate(0.,0.,1,bad);});
    rejects([&]{slave_overrun_position_brake(bad,0.,1,vb_bin,0.,qb);});
  }
  for(double bad:{0.,-qb}) rejects([&]{slave_overrun_position_gate(0.,0.,1,bad);});
  rejects([&]{slave_overrun_position_gate(0.,0.,0,qb);});
  near(slave_overrun_position_gate(-std::numeric_limits<double>::max(),1.,1,
    std::numeric_limits<double>::min()),1.);
  Settings s;s.control_mode=ControlMode::DifferentialTorque;s.stiffness=1000.;
  s.local_damping=.5;s.coupling_damping=.25;s.friction_compensation_fraction=0.;
  s.research_overrun_range=true;s.research_margin_064=true;s.research_slave_overrun_brake=true;
  s.research_slave_overrun_position_gate=true;s.validate();
  std::array<Sample,2> samples{{{1.,0.,0.,0.,1},{1.,0.,0.,0.,1}}};
  auto desired=shared_reference_targets(samples,{0.,0.},s);std::array<AxisLimits,2> limits{};
  CommonTimePositions positions;positions.time=1.;positions.position={0.,0.};
  rejects([&]{symmetric_targets(desired,samples,limits,s,1.,{},positions);});
  rejects([&]{symmetric_targets(desired,samples,limits,s,0.,{},positions);});
  rejects([&]{symmetric_targets(desired,samples,limits,s,1.,{},std::nullopt,0.);});
  rejects([&]{symmetric_targets(desired,samples,limits,s,1.,{},positions,nan);});
  s.research_slave_overrun_brake=false;rejects([&]{s.validate();});s.research_slave_overrun_brake=true;
  s.research_overrun_range=false;rejects([&]{s.validate();});
  size_t recorded=0;
  if (argc==2) {
    std::ifstream input(argv[1]);assert(input);
    double va,vb,e,gate,brake,oldff,newff,oldnative,newnative;
    while (input>>va>>vb>>e>>gate>>brake>>oldff>>newff>>oldnative>>newnative) {
      double g=slave_overrun_position_gate(e,vb,1,qb);
      double b=slave_overrun_brake(va,vb,1,vb_bin);
      near(g,gate);near(b,brake);near(oldff+g*b,newff);
      // Real MIT codec, not the Python transcription used in the analysis.
      near(oldnative+encoded_ff(oldff+g*b)-encoded_ff(oldff),newnative);
      ++recorded;
    }
    assert(input.eof() && recorded==15505);
  } else assert(argc==1);
  std::cout<<laws<<" signed gate laws, "<<cases<<" encoded core/budget/recovery cases, "
           <<recorded<<" saved AB406 updates passed\n";
}
