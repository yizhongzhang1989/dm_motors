// Saved-state calculation only; no ROS, device access or plant prediction.
#include "bounded_unloaded_reference.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
int main(int argc,char** argv) {
  if(argc!=3)throw std::runtime_error("Expected saved input and new CSV output");
  std::ifstream input(argv[1]);std::ofstream output(argv[2]);
  if(!input || !output)throw std::runtime_error("Replay file unavailable");
  output<<std::setprecision(17)<<"index,requested,position,code,bound,limited\n";
  size_t index=0,rows=0,limited=0;double p,q,v,age,maximum=0.;
  while(input>>index>>p>>q>>v>>age) {
    const auto value=surface_research::bounded_unloaded_reference::govern(p,q,v,age);
    output<<index<<','<<p<<','<<value.position<<','<<value.code<<','<<value.bound<<','<<value.limited<<'\n';
    ++rows;limited+=value.limited;maximum=std::max(maximum,value.bound);
  }
  if(!input.eof() || !rows)throw std::runtime_error("Malformed saved input");
  std::cout<<std::setprecision(17)<<"{\"rows\":"<<rows<<",\"limited\":"<<limited
    <<",\"maximum_bound\":"<<maximum<<",\"hardware_admission\":false}\n";
}
