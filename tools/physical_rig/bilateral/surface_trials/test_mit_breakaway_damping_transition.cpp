#include "mit_breakaway_policy.hpp"
#include <iostream>
using namespace mit_breakaway;
double q(double x){return std::floor((x+12.5)/bin)*bin-12.5;}
void check(bool b,const char*s){if(!b)throw std::runtime_error(s);}
int main(){try{
  // C motion alone must not reduce damping. Quantized A movement enables a
  // finite, monotonic 40ms ramp; no release is admitted before its endpoint.
  int total_changes=0;double largest_step=0;
  for(double cv:{0.,-2*100./4095.,-4*100./4095.}){
    Policy p(0);int previous_kd=491;double previous_tau=0,first=-1;
    for(int i=0;i<300;++i){
      double t=i*.002,aq=q(.04*std::max(0.,t-.17));
      p.observe({t,aq,q(-.04*t),.04,cv});auto d=p.at(i,t);
      check(d.damping_code<=previous_kd,"Damping increased");
      if(aq-q(0)<bin)check(d.damping_code==491,"Damping faded before A motion");
      if(d.damping_code<491&&first<0)first=t;
      if(d.phase==Withdraw||d.phase==Recover)check(d.damping_code==164,"Early force release");
      int ff=Policy::baseline_ff(d.damping_code)-int(std::lround(d.force*4095/20));
      double tau=(.04-50./4095.)*d.damping_code*5/4095.+ff*20/4095.-10;
      if(d.damping_code!=previous_kd){
        ++total_changes;largest_step=std::max(largest_step,std::abs(tau-previous_tau));
        check(std::abs(tau-previous_tau)<.01,"Full D+FF step exceeds 10mNm");
      }
      if(first>=0&&t>=first+.04)check(d.damping_code==164,"Damping ramp not finite");
      previous_kd=d.damping_code;previous_tau=tau;
    }
    check(first>0&&previous_kd==164,"Ramp did not complete");
  }
  std::cout<<"{\"passed\":true,\"gain_changes\":"<<total_changes<<",\"largest_full_torque_step\":"<<largest_step<<"}\n";
  return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
