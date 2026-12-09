#include "ordinary_k20_cp82d32_26_profile.hpp"
#include "position_maxwell_spring.hpp"
#include <cassert>
#include <complex>
#include <iostream>
#include <limits>
template<class F>void rejects(F f){bool bad=false;try{f();}catch(const std::exception&){bad=true;}assert(bad);}
int main(int argc,char**argv){
  assert(argc==2);unsigned negative=0,sinusoid=0;
  for(double k:{20.,500.}){
    auto c=YAML::LoadFile(argv[1]);c["progress_assist_mode"]=36;c["stiffness"]=k;c["spring_high_frequency_ratio"]=k==20.?1.75:.1;c["spring_transition_time"]=.5;
    ordinary_k20_c26::read_selection(c);
    for(const auto field:{"spring_high_frequency_ratio","spring_transition_time","local_damping","coupling_damping"}){
      auto bad=YAML::Clone(c);bad[field]=c[field].as<double>()+.001;rejects([&]{ordinary_k20_c26::read_selection(bad);});++negative;
    }
    for(const auto field:{"nearest_feedforward","zero_start_spring"}){
      auto bad=YAML::Clone(c);bad[field]=!c[field].as<bool>();rejects([&]{ordinary_k20_c26::read_selection(bad);});++negative;
    }
    for(double frequency:{.5,1.,4.,6.,20.,80.}){
      surface_research::PositionMaxwellSpring response(k);const double dt=.002,omega=2*std::acos(-1.)*frequency;
      const std::complex<double> z=std::exp(std::complex<double>(0,omega*dt));
      const auto sd=(2/dt)*(1.-1./z)/(1.+1./z);
      const double ratio=k==20.?1.75:.1;
      const auto transfer=ratio+(1-ratio)/(1.+.5*sd)+(30./k)*.04*sd/(1.+.04*sd);
      for(int i=0;i<10000;++i){const double t=i*dt,signal=std::sin(omega*t)*.002;
        const double output=response.update(signal,t);
        if(i>7000){assert(std::abs(output-std::imag(transfer*std::exp(std::complex<double>(0,omega*t)))*.002)<1e-12);++sinusoid;}
      }
    }
    surface_research::PositionMaxwellSpring response(k),clone(k);
    assert(response.update(.3,1.)==0.);assert(response.update(.3,1.)==0.);
    clone.update(.3,1.);
    for(double time:{.99,1.021,std::numeric_limits<double>::quiet_NaN()}){rejects([&]{response.update(.2,time);});}
    rejects([&]{response.update(.31,1.);});rejects([&]{response.update(std::numeric_limits<double>::infinity(),1.001);});
    assert(response.update(.2,1.002)==clone.update(.2,1.002));
    response.reset();assert(response.update(-.4,2.)==0.);
    // An irregular-step analytic constant-input response after the first step.
    response.reset();response.update(0.,0.);double time=0.;
    for(int i=1;i<=120000;++i){time+=i%2?.00004:.00006;response.update(1.,time);
      const double shifted=time-.00002;
      const double slow=1-std::exp(-shifted/.5),relaxed=1-std::exp(-shifted/.04);
      const double ratio=k==20.?1.75:.1,expected=ratio+(1-ratio)*slow+(30./k)*(1-relaxed);
      assert(std::abs(response.first()-slow)<3e-7 && std::abs(response.second()-relaxed)<3e-7);
      assert(std::abs(response.output()-expected)<5e-7);
    }
    assert(std::abs(response.output()-1.)<1e-5);
  }
  for(double k:{0.,50.,1000.,std::numeric_limits<double>::quiet_NaN()}){rejects([&]{surface_research::PositionMaxwellSpring bad(k);});}
  std::cout<<"Two selected profiles; "<<negative<<" profile rejections; "<<sinusoid
    <<" sinusoidal samples match independent discrete transfer, 240000 irregular steps match continuous step; reset/duplicate/error atomicity checks passed\n";
}
