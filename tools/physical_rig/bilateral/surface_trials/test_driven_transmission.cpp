#include "driven_transmission.hpp"
#include <iostream>
#include <limits>
using namespace driven_transmission;
void require(bool v) {if(!v)throw std::runtime_error("Transmission test failed");}
int main() {
  size_t steps=0;
  // Fixed boundary, free gap: inertia is unconstrained until a flank is reached.
  {OutputLoad p({.002,100,0,.1,0,0,0,0},0,0,.01);
   auto s=p.step(0,.001);require(std::abs(s.v-.01)<1e-15 && std::abs(s.q-.00001)<1e-15);}
  // Exact backward-Euler linear spring result, independent analytic expression.
  {OutputLoad p({.002,100,0,0,0,0,0,0},0,0);
   auto s=p.step(.001,.001);require(std::abs(s.v-(.1/(2.+.1)))<1e-14);}
  // Parallel damping transmits a moving-boundary force even inside the gap.
  {OutputLoad p({.002,100,.1,.1,0,0,0,0},0,0);
   auto s=p.step(.001,.001);require(std::abs(s.v-(.1/(2.+.1)))<1e-14);}
  // Static threshold without a boundary-velocity damping impulse, then breakaway.
  for(double sign:{-1.,1.}) {
   OutputLoad p({.002,100,0,.001,.02,.03,.05,0},0,0);
   auto stuck=p.step(sign*.0014,.001);require(stuck.q==0 && stuck.v==0);
   auto moving=p.step(sign*.002,.001);require(sign*moving.v>0);
   double energy=moving.storage;
   for(int i=0;i<32000;++i) {auto s=p.step(sign*.002,1./32000);require(s.storage<=energy+1e-12);energy=s.storage;++steps;}
  }
  // Passive work identity and monotone numerical dissipation through gap crossings,
  // reversals and friction transitions over the parameter corners used below.
  for(double k:{50.,200.})for(double h:{0.,.003})for(double d:{0.,.1}) {
   OutputLoad p({.001,k,d,h,.015,.0468,.061,.004},0,.002);
   const double e0=p.storage();double work=0,loss=0,last=e0;
   for(int i=1;i<=64000;++i) {double t=i/32000.;auto s=p.step(.025*std::sin(6*t),1./32000);
     work+=s.boundary_work;loss+=s.friction_loss+s.damping_loss+s.numerical_loss;
     require(std::abs(s.energy_residual)<1e-10 && s.numerical_loss>=-1e-12);last=s.storage;++steps;}
   require(std::abs(last-e0-work+loss)<1e-9);
  }
  for(double bad:{0.,-.1,std::numeric_limits<double>::quiet_NaN()}) {
    bool rejected=false;try {OutputLoad p({bad,100,0,0,0,0,0,0},0,0);}catch(const std::invalid_argument&){rejected=true;}require(rejected);
  }
  std::cout<<"{\"passed\":true,\"energy_test_steps\":"<<steps<<"}\n";
}
