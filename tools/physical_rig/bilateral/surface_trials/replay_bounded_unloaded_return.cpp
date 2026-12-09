// Saved-state calculation and exact parsed plan validation; no plant prediction.
#include "bounded_unloaded_return_plan.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
int main(int argc,char** argv) {
  if(argc!=4) throw std::runtime_error("Expected plan, saved input and new CSV output");
  std::ifstream plan_input(argv[1]);const auto plan=rig_plan::parse(plan_input);
  surface_research::bounded_unloaded_return::validate_plan(plan);
  std::ifstream input(argv[2]);std::ofstream output(argv[3]);
  if(!input || !output) throw std::runtime_error("Replay file unavailable");
  output<<std::setprecision(17)<<"index,requested,kp,position,code,bound,limited\n";
  size_t index=0,rows=0,limited=0;double p,q,v,age,kp,maximum=0.;
  while(input>>index>>p>>q>>v>>age>>kp) {
    const auto r=surface_research::bounded_unloaded_return::govern(p,q,v,age,kp);
    output<<index<<','<<p<<','<<kp<<','<<r.position<<','<<r.code<<','<<r.bound<<','<<r.limited<<'\n';
    ++rows;limited+=r.limited;maximum=std::max(maximum,r.bound);
  }
  if(!input.eof() || !rows) throw std::runtime_error("Malformed saved input");
  std::cout<<std::setprecision(17)<<"{\"plan_validated\":true,\"rows\":"<<rows<<",\"limited\":"<<limited
    <<",\"maximum_bound\":"<<maximum<<",\"hardware_admission\":false}\n";
}
