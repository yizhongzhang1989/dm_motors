// Independent exhaustive codec oracle, including deliberately infeasible cases.
#include "bounded_unloaded_reference.hpp"
#include <cassert>
#include <iostream>
#include <limits>
#include <random>
namespace b = surface_research::bounded_unloaded_reference;
int main() {
  std::mt19937 random(1612);
  size_t feasible=0, rejected=0, limited=0;
  for (int i=0;i<1000;++i) {
    const int measured_code = 1000+int(random()%63000);
    const int wanted = std::clamp(measured_code+int(random()%1601)-800,0,65534);
    const double measured=-12.5+measured_code*b::bin, requested=b::center(wanted);
    const double velocity=(int(random()%1001)-500)/1000.;
    const double age=(random()%6000)/1e6;
    int oracle=-1;
    for (int k=std::max(0,std::min(wanted,measured_code)-1);
         k<=std::min(65534,std::max(wanted,measured_code)+1);++k) {
      const double p=b::center(k);
      if (p<std::min(requested,measured)-1e-12 || p>std::max(requested,measured)+1e-12) continue;
      const auto bound=surface_research::static_loading_bound(p,0,b::kp,b::kd,0,measured,velocity,age);
      if (bound<=b::bound_limit && (oracle<0 || std::abs(k-wanted)<std::abs(oracle-wanted))) oracle=k;
    }
    try {
      const auto result=b::govern(requested,measured,velocity,age);
      assert(oracle>=0 && result.code==oracle && result.bound<=.65);
      assert(surface_research::admit_static_loading(result.position,0,b::kp,b::kd,0,measured,velocity,age)<=.65);
      ++feasible;limited+=result.limited;
    } catch (const std::runtime_error&) {assert(oracle<0);++rejected;}
  }
  assert(feasible>0 && rejected>0 && limited>0);
  for (const double bad: {-.001,.006,std::numeric_limits<double>::quiet_NaN()}) {
    bool threw=false;try {(void)b::govern(b::center(50000),b::center(50000),0,bad);}
    catch(const std::runtime_error&) {threw=true;}assert(threw);
  }
  for (const double bad: {.501,std::numeric_limits<double>::infinity()}) {
    bool threw=false;try {(void)b::govern(b::center(50000),b::center(50000),bad,.001);}
    catch(const std::runtime_error&) {threw=true;}assert(threw);
  }
  bool threw=false;try {(void)b::govern(.1*b::bin,0.,0.,.001);}
  catch(const std::runtime_error&) {threw=true;}assert(threw);
  // Allowed midpoint roundoff must be included in the bound actually reported.
  const double measured=-12.5+50000*b::bin;
  const auto rounded=b::govern(b::center(50005)+5e-11,measured,0.,.001);
  assert(rounded.bound==surface_research::static_loading_bound(rounded.position,0,b::kp,b::kd,0,measured,0.,.001));
  std::cout<<"{\"oracle_cases\":1000,\"feasible\":"<<feasible
    <<",\"rejected\":"<<rejected<<",\"limited\":"<<limited
    <<",\"invalid_input_cases\":6,\"roundoff_case\":1,\"hardware_admission\":false}\n";
}
