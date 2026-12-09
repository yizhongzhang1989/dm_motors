// Offline stdin replay only; deliberately no ROS, CAN, or motor dependencies.
#include "withdrawal_progress_governor.hpp"
#include <iomanip>
#include <iostream>
#include <string>
int main() {
  using G=surface_research::WithdrawalProgressGovernor;
  int anchor;double clearance,go;std::uint64_t epoch;
  if(!(std::cin>>anchor>>clearance>>epoch>>go))return 3;
  G kernel(anchor,clearance,epoch,go);G::Input in;std::string raw;
  std::uint64_t count=0,skipped=0;bool failed=false;std::string reason;int failed_index=-1;
  std::cout<<std::setprecision(17)<<"index,now,frame_ns,position,velocity,kp,kd,alpha,progress,increment,nominal_increment,pcode,vcode,Pcode,bound,age,planning_bound,planning_age\n";
  while(std::cin>>in.index>>in.now>>in.epoch>>in.frame_ns>>raw) {
    if(failed){++skipped;continue;}
    if(raw.size()!=16)return 3;
    for(unsigned j=0;j<8;++j)in.raw[j]=static_cast<unsigned char>(std::stoul(raw.substr(2*j,2),nullptr,16));
    try {
      const auto p=kernel.preview(in);kernel.commit(in,p);++count;
      std::cout<<p.index<<','<<in.now<<','<<in.frame_ns<<','<<p.position<<','<<p.velocity<<','<<p.kp<<','<<p.kd<<','
        <<p.alpha<<','<<p.progress<<','<<p.increment<<','<<p.nominal_increment<<','<<p.position_code<<','<<p.velocity_code<<','
        <<p.p_code<<','<<p.bound<<','<<p.age<<','<<p.planning_bound<<','<<p.planning_age<<'\n';
    }catch(const std::exception& e){failed=true;reason=e.what();failed_index=in.index;}
  }
  if(!std::cin.eof())return 3;
  kernel.withdraw();
  std::cerr<<std::setprecision(17)<<"{\"all_available_inputs_consumed_without_failure\":"<<(failed?"false":"true")
    <<",\"selected\":"<<count<<",\"skipped_after_failure\":"<<skipped<<",\"failed_index\":"<<failed_index
    <<",\"reason\":\""<<reason<<"\",\"progress\":"<<kernel.progress()<<"}\n";
  return failed?2:0;
}
