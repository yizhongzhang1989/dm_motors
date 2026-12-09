#include "phase_velocity_fir.hpp"
#include <cassert>
#include <iostream>
#include <limits>
#include <random>
using surface_research::PhaseVelocityFIR;
template<class F> void rejects(F operation) {bool failed=false;try {operation();}catch(const std::invalid_argument&){failed=true;}assert(failed);}
int main() {
  std::mt19937_64 random(217);std::uniform_real_distribution<double> uniform(-1.,1.);
  std::size_t compared=0;double worst=0.;
  for (int trial=0;trial<100;++trial) {
    PhaseVelocityFIR::Parameters p{};std::array<std::array<long double,8>,2> coefficients{};
    for (std::size_t a=0;a<2;++a) {
      for (double &x:p[a])x=uniform(random);
      for (std::size_t j=0;j<7;++j){coefficients[a][j]+=p[a][j];coefficients[a][j+1]-=p[a][j];}
      long double norm=0;for(auto x:coefficients[a])norm+=std::abs(x);
      double scale=static_cast<double>(4.095L/norm)*.999;
      for(double&x:p[a])x*=scale;
      coefficients[a]={};for(std::size_t j=0;j<7;++j){coefficients[a][j]+=p[a][j];coefficients[a][j+1]-=p[a][j];}
    }
    PhaseVelocityFIR filter(p);std::array<std::array<long double,8>,2> independent{};
    for(int tick=0;tick<2000;++tick) {
      std::array<double,2> input{{.1+uniform(random)*100./4095.,-.2+uniform(random)*100./4095.}};
      for(std::size_t a=0;a<2;++a){if(tick==0)independent[a].fill(input[a]);else{for(std::size_t j=7;j>0;--j)independent[a][j]=independent[a][j-1];independent[a][0]=input[a];}}
      const auto got=filter.update(input,tick*.002);
      for(std::size_t a=0;a<2;++a){long double expected=0.;for(std::size_t j=0;j<8;++j)expected+=coefficients[a][j]*independent[a][j];double error=std::abs(got[a]-static_cast<double>(expected));worst=std::max(worst,error);assert(error<1e-13);assert(std::abs(got[a])<=.1+1e-12);++compared;}
    }
    filter.reset();for(int i=0;i<20;++i){auto q=filter.update({.73,-.51},i*.002);assert(q[0]==0.&&q[1]==0.);}
    const auto history=filter.history();const auto time=filter.time();
    rejects([&]{filter.update({0.,0.},time);});rejects([&]{filter.update({0.,0.},time+.005);});rejects([&]{filter.update({0.,std::numeric_limits<double>::quiet_NaN()},time+.002);});assert(filter.history()==history&&filter.time()==time);
  }
  PhaseVelocityFIR zero;for(int i=0;i<20000;++i){auto r=zero.update({uniform(random)*10,uniform(random)*10},i*.002);assert(r[0]==0.&&r[1]==0.);}
  PhaseVelocityFIR::Parameters bad{};bad[0][0]=3;rejects([&]{PhaseVelocityFIR f(bad);});bad={};bad[1][3]=std::numeric_limits<double>::infinity();rejects([&]{PhaseVelocityFIR f(bad);});
  std::cout<<compared<<" long-double raw FIR comparisons; 100 constant/invalid-state cases; 20000 exact zero-default pairs; max error "<<worst<<'\n';
}
