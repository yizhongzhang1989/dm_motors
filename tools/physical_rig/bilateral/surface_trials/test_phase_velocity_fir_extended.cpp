#include "phase_velocity_fir.hpp"
#include "phase_velocity_fir_extended.hpp"
#include <cassert>
#include <iostream>
#include <limits>
#include <random>
using surface_research::PhaseVelocityFIR;
using FIR8=surface_research::PhaseVelocityFIRExtended<8>;
using FIR16=surface_research::PhaseVelocityFIRExtended<16>;
template<class F> void rejects(F operation){bool bad=false;try{operation();}catch(const std::invalid_argument&){bad=true;}assert(bad);}
int main(){
 std::mt19937_64 random(218);std::uniform_real_distribution<double> uniform(-1.,1.);
 std::size_t comparisons=0,parities=0;double worst=0.;
 for(int trial=0;trial<100;++trial){
  FIR16::Parameters p{};std::array<std::array<long double,16>,2> coefficients{};
  for(std::size_t a=0;a<2;++a){
   for(double &v:p[a])v=uniform(random);
   for(std::size_t j=0;j<15;++j){coefficients[a][j]+=p[a][j];coefficients[a][j+1]-=p[a][j];}
   long double norm=0.;for(auto v:coefficients[a])norm+=std::abs(v);for(double&v:p[a])v*=static_cast<double>(4.L/norm);
   coefficients[a]={};for(std::size_t j=0;j<15;++j){coefficients[a][j]+=p[a][j];coefficients[a][j+1]-=p[a][j];}
  }
  FIR16 filter(p);std::array<std::array<long double,16>,2> independent{};
  for(int tick=0;tick<2000;++tick){
   std::array<double,2> v{{.1+uniform(random)*100./4095.,-.2+uniform(random)*100./4095.}};
   for(std::size_t a=0;a<2;++a){if(tick==0)independent[a].fill(v[a]);else{for(std::size_t j=15;j>0;--j)independent[a][j]=independent[a][j-1];independent[a][0]=v[a];}}
   auto got=filter.update(v,tick*.002);
   for(std::size_t a=0;a<2;++a){long double expected=0.;for(std::size_t j=0;j<16;++j)expected+=coefficients[a][j]*independent[a][j];double error=std::abs(got[a]-static_cast<double>(expected));worst=std::max(worst,error);assert(error<1e-13&&std::abs(got[a])<=.1+1e-12);++comparisons;}
  }
  filter.reset();for(int i=0;i<20;++i){auto q=filter.update({.73,-.51},i*.002);assert(q[0]==0.&&q[1]==0.);}
  const auto history=filter.history();const auto time=filter.time();rejects([&]{filter.update({0.,0.},time);});rejects([&]{filter.update({0.,0.},time+.005);});rejects([&]{filter.update({0.,std::numeric_limits<double>::quiet_NaN()},time+.002);});assert(filter.history()==history&&filter.time()==time);
 }
 PhaseVelocityFIR::Parameters small{};for(auto&axis:small)for(double&v:axis)v=.1*uniform(random);FIR16::Parameters embedded{};for(int a=0;a<2;++a)for(int j=0;j<7;++j)embedded[a][j]=small[a][j];
 PhaseVelocityFIR original(small);FIR8 compatible(small);FIR16 longer(embedded);
 for(int i=0;i<20000;++i){std::array<double,2> v{{uniform(random),uniform(random)}};auto a=original.update(v,i*.002),b=compatible.update(v,i*.002),c=longer.update(v,i*.002);assert(a==b&&a==c);parities+=2;}
 FIR16 zero;for(int i=0;i<20000;++i){auto r=zero.update({uniform(random)*10,uniform(random)*10},i*.002);assert(r[0]==0.&&r[1]==0.);}
 FIR16::Parameters bad{};bad[0][0]=3;rejects([&]{FIR16 f(bad);});bad={};bad[1][12]=std::numeric_limits<double>::infinity();rejects([&]{FIR16 f(bad);});
 std::cout<<comparisons<<" long-double raw16tap comparisons; "<<parities<<" exact old8/extended8/embedded16 pairs; 100 constant/invalid-state cases; 20000 exact zero pairs; max error "<<worst<<'\n';
}
