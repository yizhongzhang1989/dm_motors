#include "single_probe_profile.hpp"
#include <cassert>
#include <fstream>
#include <iostream>
#include <sstream>
#include <iomanip>
int main(int argc,char **argv) {
  using namespace single_c_probe;
  assert(argc==3 && !bidirectional_probe);
  std::ifstream input(argv[1]);unsigned axis,index,n=0;double p,v,k,d,f;std::string expected;
  while(input>>axis>>index>>p>>v>>k>>d>>f>>expected) {
    if(n>=26002)break; // Extra anchors belong to the separate protocol test.
    const auto target=axis==1?ac_damped_position40_identification::a_target(index):ac_damped_position40_identification::c_target(index);
    assert(target.position==p && target.velocity==v && target.kp==k && target.kd==d && target.torque==f);
    const auto wire=dm_motor::mit_frame(axis,{p,v,k,d,f},{12.5,50.,10.});std::ostringstream s;s<<std::hex<<std::setfill('0');
    for(auto byte:wire.data)s<<std::setw(2)<<unsigned(byte);
    assert(s.str()==expected);++n;
  }
  assert(n==26002);unsigned schedules=0;
  for(int elapsed:{0,20,100,23000,23150,23300,23450,23600,23750,23900,24200,24500,24650,24800,24950,25100,25250,25400,25700,26000})
    for(const std::string order:{"same","Afirst2","Cfirst2","Afirst50","Cfirst50"})for(int issue:{0,4}) {
      configure_timing("posbi_e"+std::to_string(elapsed)+"_"+order+"_d"+std::to_string(issue));
      assert(bidirectional_probe && emergency_schedule && !moving_mode);
      assert(std::min(disable_sent,a_disable_sent)==go_begin+(elapsed+issue)*32);
      assert(finish-std::max(disable_sent,a_disable_sent)-2*latency==64000);
      assert(kind_at(disable_sent)==Kind::Disable && a_kind_at(a_disable_sent)==Kind::Disable);
      assert(zero_sent>finish);++schedules;
    }
  native_p_code=328;native_d_code=128;
  std::ifstream plan_input(argv[2]);auto plan=rig_plan::parse(plan_input);validate_plan(plan);
  auto bad=plan;bad.axes.at(3)[11700].target.torque+=20./4095.;bool rejected=false;
  try{validate_plan(bad);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
  for(const char *bad_timing:{"posbi_e26001_same_d0","posbi_e26000_same_d5","posbi_e-1_same_d0","posbi_e26000_Bfirst_d0"}) {
    rejected=false;try{configure_timing(bad_timing);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
  }
  std::cout<<n<<" exact profile/codec rows; "<<schedules<<" finite STOP schedules and malformed input rejection passed\n";
}
