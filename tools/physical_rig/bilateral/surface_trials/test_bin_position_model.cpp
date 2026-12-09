#include "ordinary_k20_cp82d32_26_profile.hpp"
#include "bin_consistent_position.hpp"
#include <cassert>
#include <iostream>
template<class F>void rejects(F f){bool bad=false;try{f();}catch(const std::exception&){bad=true;}assert(bad);}
int main(int argc,char**argv){
 assert(argc==2);unsigned negative=0;
 for(double k:{20.,500.}){
  auto c=YAML::LoadFile(argv[1]);c["progress_assist_mode"]=32;c["stiffness"]=k;c["spring_high_frequency_ratio"]=k==20.?1.75:.1;c["spring_transition_time"]=.5;
  ordinary_k20_c26::read_selection(c);
  for(const auto field:{"spring_high_frequency_ratio","spring_transition_time","local_damping","coupling_damping"}){
   auto bad=YAML::Clone(c);bad[field]=c[field].as<double>()+.001;rejects([&]{ordinary_k20_c26::read_selection(bad);});++negative;
  }
  for(const auto field:{"nearest_feedforward","zero_start_spring"}){
   auto bad=YAML::Clone(c);bad[field]=!c[field].as<bool>();rejects([&]{ordinary_k20_c26::read_selection(bad);});++negative;
  }
  auto bad=YAML::Clone(c);bad["stiffness"]=1000.;bad["spring_high_frequency_ratio"]=.05;bad["spring_transition_time"]=1.5;
  rejects([&]{ordinary_k20_c26::read_selection(bad);});++negative;
 }
 std::cout<<"Two bin-position profiles and "<<negative<<" negative selections passed\n";
}
