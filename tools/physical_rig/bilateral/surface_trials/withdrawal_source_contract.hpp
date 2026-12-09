#pragma once
#include "withdrawal_progress_governor.hpp"
#include "plan.hpp"
#include <fstream>
#include <iomanip>
#include <iterator>
#include <openssl/evp.h>
#include <sstream>
namespace surface_research {
// Select against the same absolute grid used by the governor. Subtracting
// two large clocks first can round an exact tick below its relative knot.
inline int withdrawal_plan_index(double go,double sampled_at) {
  if(!std::isfinite(go)||go<0||!std::isfinite(sampled_at))
    throw std::runtime_error("Invalid withdrawal source clock");
  int lo=0,hi=13001;
  while(lo<hi) {
    const int mid=lo+(hi-lo)/2;
    if(sampled_at<go+mid/500.)hi=mid;else lo=mid+1;
  }
  return lo-1;
}
inline std::string withdrawal_sha256(const std::string& path) {
  std::ifstream in(path,std::ios::binary);
  if(!in)throw std::runtime_error("Cannot read withdrawal plan for digest");
  const std::string bytes{std::istreambuf_iterator<char>(in),{}};
  unsigned char digest[EVP_MAX_MD_SIZE];unsigned size=0;
  if(!EVP_Digest(bytes.data(),bytes.size(),digest,&size,EVP_sha256(),nullptr) || size!=32)
    throw std::runtime_error("Withdrawal plan digest failed");
  std::ostringstream s;s<<std::hex<<std::setfill('0');
  for(unsigned i=0;i<size;++i)s<<std::setw(2)<<unsigned(digest[i]);
  return s.str();
}
inline rig_plan::Target withdrawal_nominal(int i,int anchor,double clearance) {
  using G=WithdrawalProgressGovernor;
  if(i<0 || i>13000 || anchor<0 || anchor>=65535 || !std::isfinite(clearance) || clearance<0 || clearance>.25)
    throw std::runtime_error("Withdrawal plan binding domain");
  const double t=i/500.;double held=clearance+.035,delta;
  if(t<=6.)delta=-held*G::smooth((t-1.)/5.);
  else if(t<=9.)delta=-held;
  else {held+=.012*G::smooth((t-9.)/2.);delta=-held+(t<=15.5?0.:G::nominal(t));}
  const long pc=anchor+G::even_round(delta/G::bin);
  if(pc<0 || pc>=65535)throw std::runtime_error("Withdrawal plan position headroom");
  const int p=t<=9. ? 123 : t<=11. ? 123+int(G::even_round(16*G::smooth((t-9.)/2.))) : G::gain(i);
  return {(pc+.5)*G::bin-12.5,0.,(p+.5)*500/4095.,1638.5*5/4095.,0.};
}
inline void validate_withdrawal_plan(const rig_plan::Plan& plan,int anchor,double clearance) {
  if(plan.axes.size()!=1 || !plan.axes.count(3) || plan.duration!=26. || plan.axes.at(3).size()!=13001)
    throw std::runtime_error("Withdrawal plan grid differs");
  for(int i=0;i<=13000;++i) {
    const auto t=withdrawal_nominal(i,anchor,clearance);const auto& k=plan.axes.at(3)[i];
    if(k.time!=i/500. || k.target.position!=t.position || k.target.velocity!=t.velocity ||
       k.target.kp!=t.kp || k.target.kd!=t.kd || k.target.torque!=t.torque)
      throw std::runtime_error("Withdrawal exact nominal plan differs at index"+std::to_string(i));
  }
}
} // namespace surface_research
