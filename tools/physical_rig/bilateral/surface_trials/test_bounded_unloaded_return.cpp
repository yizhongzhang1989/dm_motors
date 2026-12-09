// Independent exhaustive native-code oracle for every selected gain.
#include "bounded_unloaded_return_plan.hpp"
#include <cassert>
#include <iostream>
#include <limits>
#include <random>
#include <functional>
namespace b=surface_research::bounded_unloaded_return;
int main() {
  std::mt19937 random(1640);size_t feasible=0,rejected=0,limited=0,negative=0;
  for(int code=82;code<=246;++code) for(int i=0;i<20;++i) {
    const double kp=b::gain(code);
    const int mc=1000+int(random()%63000),wanted=std::clamp(mc+int(random()%1601)-800,0,65534);
    const double q=-12.5+mc*b::bin,p=b::center(wanted),v=(int(random()%1001)-500)/1000.,age=(random()%6000)/1e6;
    int oracle=-1;
    for(int k=std::max(0,std::min(wanted,mc)-1);k<=std::min(65534,std::max(wanted,mc)+1);++k) {
      const double candidate=b::center(k);
      if(candidate<std::min(p,q)-1e-12 || candidate>std::max(p,q)+1e-12) continue;
      const double bound=surface_research::static_loading_bound(candidate,0,kp,b::kd,0,q,v,age);
      if(bound<=.65 && (oracle<0 || std::abs(k-wanted)<std::abs(oracle-wanted))) oracle=k;
    }
    try {
      const auto result=b::govern(p,q,v,age,kp);
      assert(oracle>=0 && result.code==oracle && result.bound<=.65);
      assert(result.bound==surface_research::static_loading_bound(result.position,0,kp,b::kd,0,q,v,age));
      ++feasible;limited+=result.limited;
    } catch(const std::runtime_error&) { assert(oracle<0);++rejected; }
  }
  assert(feasible && rejected && limited);
  const auto reject=[&](const std::function<void()>& f){bool threw=false;try{f();}catch(const std::runtime_error&){threw=true;}assert(threw);++negative;};
  const double p=b::center(50000),nan=std::numeric_limits<double>::quiet_NaN();
  for(double kp:{b::gain(81),b::gain(247),30.,nan,1e100}) reject([&]{b::govern(p,p,0,.001,kp);});
  for(double age:{-.001,.006,nan}) reject([&]{b::govern(p,p,0,age,b::gain(246));});
  for(double v:{.501,std::numeric_limits<double>::infinity()}) reject([&]{b::govern(p,p,v,.001,b::gain(82));});
  reject([&]{b::govern(.1*b::bin,0,0,.001,b::gain(82));});
  for(int code:{82,164,246}) {
    const auto r=b::govern(p+5e-11,p,0,.001,b::gain(code));
    assert(r.bound==surface_research::static_loading_bound(r.position,0,b::gain(code),b::kd,0,p,0,.001));
  }
  rig_plan::Plan plan;plan.duration=26.;
  for(size_t i=0;i<=13000;++i)plan.axes[3].push_back({i/500.,{p,0,b::gain(b::gain_code(i)),b::kd,0}});
  b::validate_plan(plan);
  for(size_t i:{0,4000,9001,9125,9249,9250,13000}) {
    auto bad=plan;bad.axes[3][i].target.kp=b::gain(b::gain_code(i)==246?245:246);
    reject([&]{b::validate_plan(bad);});
  }
  auto bad=plan;bad.axes[3].pop_back();reject([&]{b::validate_plan(bad);});
  bad=plan;bad.axes[3][5000].time+=.0001;reject([&]{b::validate_plan(bad);});
  bad=plan;bad.axes[3][5000].target.position+=.1*b::bin;reject([&]{b::validate_plan(bad);});
  bad=plan;bad.axes[3][5000].target.velocity=.001;reject([&]{b::validate_plan(bad);});
  bad=plan;bad.axes[3][5000].target.torque=.001;reject([&]{b::validate_plan(bad);});
  bad=plan;bad.axes[3][5000].target.kd=1.;reject([&]{b::validate_plan(bad);});
  reject([&]{b::gain_code(13001);});
  std::cout<<"{\"oracle_cases\":3300,\"gain_codes\":165,\"feasible\":"<<feasible<<",\"rejected\":"<<rejected
    <<",\"limited\":"<<limited<<",\"negative_cases\":"<<negative<<",\"hardware_admission\":false}\n";
}
