// Reconstruct the selected source on published histories. Not a plant model.
#include "bounded_contact_fixed_hold.hpp"
#include "bounded_k200_contact_plan.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
int main(int argc,char**argv) {
  if(argc!=4)throw std::runtime_error("Expected plan, saved input and new CSV output");
  std::ifstream p(argv[1]);auto plan=rig_plan::parse(p);
  surface_research::bounded_k200_contact::validate_plan(plan);
  std::ifstream input(argv[2]);std::ofstream output(argv[3]);
  if(!input||!output)throw std::runtime_error("Replay file unavailable");
  surface_research::bounded_contact_fixed_hold::Reference state;
  size_t index=0,rows=0,limited=0,held=0;int active=0;
  double elapsed,nominal,q,v,age,kp,maximum=0.;
  output<<std::setprecision(17)<<"index,requested,kp,position,code,bound,limited,held_requested_reference,hold_reference_active,hold_reference_latched,hold_reference_position,hold_reference_elapsed\n";
  while(input>>index>>elapsed>>active>>nominal>>q>>v>>age>>kp) {
    if(index!=rows||(active!=0&&active!=1))throw std::runtime_error("Invalid replay sequence/phase");
    auto proposed=state;
    const auto value=proposed.govern(elapsed,active==1,nominal,q,v,age,kp);
    const auto&r=value.output;state=proposed;
    output<<index<<','<<nominal<<','<<kp<<','<<r.position<<','<<r.code<<','<<r.bound<<','<<r.limited
      <<','<<value.requested<<','<<value.hold_active<<','<<state.latched<<','<<state.position<<','<<state.latched_elapsed<<'\n';
    ++rows;limited+=r.limited;held+=value.hold_active;maximum=std::max(maximum,r.bound);
  }
  if(!input.eof()||!rows)throw std::runtime_error("Malformed saved input");
  std::cout<<std::setprecision(17)<<"{\"plan_validated\":true,\"rows\":"<<rows<<",\"limited\":"<<limited
    <<",\"held_rows\":"<<held<<",\"maximum_bound\":"<<maximum<<",\"latched\":"<<(state.latched?"true":"false")
    <<",\"latch_position\":"<<state.position<<",\"latch_elapsed\":"<<state.latched_elapsed
    <<",\"hardware_admission\":false}\n";
}
