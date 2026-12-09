#include "asymmetric_fast_assist.hpp"
#include "zero_start_spring.hpp"
#include <cassert>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;

int main()
{
  using surface_research::asymmetric_fast_assist;
  for (int i=-1000;i<=1000;++i) {
    const double s=i*.001;
    auto dc=asymmetric_fast_assist(s,s,-s);
    assert(dc[0]==0. && dc[1]==surface_research::slave_spring_assist(-s)[1]);
    const auto a=asymmetric_fast_assist(0.,s,-s);
    const auto b=asymmetric_fast_assist(0.,-s,s);
    assert(std::abs(a[0])<=.08 && std::abs(a[1])<=.06 && s*a[0]>=0.);
    assert(std::abs(a[0]+b[0])<1e-14 && std::abs(a[1]+b[1])<1e-14);
  }
  Settings settings;settings.stiffness=500.;settings.control_mode=ControlMode::DifferentialTorque;
  settings.coupling_mode=CouplingMode::Bilateral;settings.direction=1;settings.feedback_age=.02;
  SpringResponse base(.1,.5,0.,.02,false), fast(.14,.5,0.,.02,false);
  std::array<dm_motor::Command,2> desired{};desired[0].p=8.;desired[1].p=-334.;
  CommonTimePositions q{};q.time=1.;q.position={8.+25./65535.,-334.};
  auto evaluate=[&](auto &response) {
    auto p=surface_research::zero_start_reference(response,desired,q,settings);
    return .64*std::tanh(-500.*((q.position[0]-p[0].p)-(q.position[1]-p[1].p))/.64);
  };
  auto first=asymmetric_fast_assist(evaluate(base),evaluate(fast),0.);
  assert(std::abs(first[0])<1e-10);
  assert(base.output()==0. && fast.output()==0.);
  assert(std::abs(evaluate(base))<1e-10 && std::abs(evaluate(fast))<1e-10);
  q.time=1.002;
  const double b=evaluate(base),f=evaluate(fast);
  assert(f<b && asymmetric_fast_assist(b,f,-b)[0]<0.);
  // With the same DC gain the A correction disappears during a fixed hold.
  for(int i=2;i<=10000;++i) {q.time=1.+i*.002;evaluate(base);evaluate(fast);}
  assert(std::abs(evaluate(base)-evaluate(fast))<1e-10);
  base.reset();fast.reset();q.time=30.;
  assert(std::abs(evaluate(base))<1e-10 && std::abs(evaluate(fast))<1e-10);
  q.time=30.021;
  for(auto * r:{&base,&fast}) {bool threw=false;try{evaluate(*r);}catch(const std::invalid_argument &){threw=true;}assert(threw);}
  for(double invalid:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    for(int axis=0;axis<3;++axis) {bool threw=false;
      try {asymmetric_fast_assist(axis==0?invalid:0.,axis==1?invalid:0.,axis==2?invalid:0.);}
      catch(const std::invalid_argument &){threw=true;}assert(threw);
    }
  }
  bool overflow=false;
  try {asymmetric_fast_assist(-std::numeric_limits<double>::max(),std::numeric_limits<double>::max(),0.);}
  catch(const std::invalid_argument &){overflow=true;}assert(overflow);
  std::cout<<"DC mapping, bounds/sign/oddness, paired first-zero, fast response, DC convergence, reset/gap and invalid inputs passed\n";
}
