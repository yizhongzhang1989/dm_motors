#include "ordinary_k20_cp82d32_26_profile.hpp"
#include <cassert>
#include <iostream>
using namespace dm_motor_bilateral_control;
template<class F>void rejects(F f){bool bad=false;try{f();}catch(const std::exception&){bad=true;}assert(bad);}
int main(int argc,char**argv){
  assert(argc==2);const auto original=YAML::LoadFile(argv[1]);unsigned dc=0,negative=0;
  for(double k:{20.,50.,100.,200.,500.,1000.}){
    auto c=YAML::Clone(original);const double high=k<=300.?35.:50.;
    const double tau=.5+std::max(0.,k-500.)/500.;
    c["progress_assist_mode"]=30;c["stiffness"]=k;c["spring_high_frequency_ratio"]=high/k;c["spring_transition_time"]=tau;
    const auto selected=ordinary_k20_c26::read_selection(c);assert(selected.stiffness==k);
    for(const auto field:{"spring_high_frequency_ratio","spring_transition_time","local_damping","coupling_damping"}){
      auto bad=YAML::Clone(c);bad[field]=c[field].as<double>()+.001;
      rejects([&]{ordinary_k20_c26::read_selection(bad);});++negative;
    }
    for(int direction:{-1,1})for(double error:{-1e-7,1e-7}){
      SpringResponse response(high/k,tau,0.,.02,false);
      assert(response.update(0.,0.,.02)==0.);assert(response.update(error,0.,.02)==0.);
      double shaped=0.,time=0.;
      for(int i=1;i<=int(std::ceil(20*tau/.002));++i){time=i*.002;shaped=response.update(error,time,.02);}
      assert(std::abs(shaped/error-1.)<1e-7);
      Settings settings;settings.control_mode=ControlMode::DifferentialTorque;settings.direction=direction;
      settings.research_cross_velocity_only=true;settings.stiffness=k;settings.local_damping=.65;settings.coupling_damping=.3;
      std::array<Sample,2> samples{{{time,shaped,0.,0.,1},{time,0.,0.,0.,1}}};std::array<AxisLimits,2> limits{};
      const auto desired=shared_reference_targets(samples,{0.,0.},settings);
      const auto out=symmetric_targets(desired,samples,limits,settings,1.);
      assert(std::abs(out.coupling_torque[1]/(direction*error)-k)<k*1e-7);
      assert(std::abs(native_gains(settings).kd-.95)<1e-12);++dc;
    }
  }
  for(double k:{19.,21.,49.,250.,999.,1001.}){
    auto bad=YAML::Clone(original);bad["progress_assist_mode"]=30;bad["stiffness"]=k;
    bad["spring_high_frequency_ratio"]=(k<=300.?35.:k<500.?35.+15.*(k-300.)/200.:50.)/k;
    bad["spring_transition_time"]=.5+std::max(0.,k-500.)/500.;
    rejects([&]{ordinary_k20_c26::read_selection(bad);});++negative;
  }
  std::cout<<dc<<" signed DC spring gain checks at six selected K values; "<<negative<<" profile negative checks passed\n";
}
