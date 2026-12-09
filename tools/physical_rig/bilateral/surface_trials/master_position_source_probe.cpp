// Offline/private protocol component. No ROS, CAN, networking or hardware I/O.
#include "master_position_loading_reference.hpp"
#include "signed_static_loading_guard.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <vector>

using Reference=surface_research::MasterPositionLoadingReference;
using Sample=surface_research::MasterRawSample;
Sample sample(uint64_t epoch,uint64_t rx,uint64_t delivery,const std::string& hex) {
  if (hex.size()!=16 || hex.find_first_not_of("0123456789abcdef")!=std::string::npos)
    throw std::runtime_error("raw sample encoding");
  Sample a{epoch,rx,delivery,"private-A",{}};
  for(unsigned i=0;i<8;++i) a.bytes[i]=std::stoul(hex.substr(2*i,2),nullptr,16);
  return a;
}
unsigned code(double x,double lo,double hi,unsigned bits) {
  if (!std::isfinite(x) || x<lo || x>hi) throw std::runtime_error("native range");
  return unsigned((x-lo)/(hi-lo)*((1u<<bits)-1));
}
int main(int argc,char** argv) {
  try {
    if(argc!=2) throw std::runtime_error("one input file required");
    std::ifstream in(argv[1]);
    uint64_t start,epoch,rx,delivery; double origin; std::string hex;
    if(!(in>>start>>epoch>>origin>>rx>>delivery>>hex)) throw std::runtime_error("entry");
    const auto entry=sample(epoch,rx,delivery,hex);
    Reference candidate(true,start,epoch,"private-A",entry,origin);
    Reference baseline(false,start,0,"",{},origin);
    std::cout<<std::setprecision(17);
    uint64_t now,actual_epoch; double planned,cp,cv,age; unsigned withdraw;
    size_t rows=0,emitted=0; bool failed=false;
    while(in>>now>>actual_epoch>>rx>>delivery>>hex>>planned>>cp>>cv>>age>>withdraw) {
      ++rows;
      // Off-path equality covers all input rows, including after candidate failure.
      if(now-start<Reference::duration_ns) {
        const auto off=baseline.update(now,planned,{});
        if(off.position!=planned || code(off.position,-12.5,12.5,16)!=code(planned,-12.5,12.5,16))
          throw std::runtime_error("default-off differs");
      }
      if(failed) continue;
      try {
        if(withdraw) { candidate.withdraw(); throw std::runtime_error("source_input_loss"); }
        const auto d=candidate.update(now,planned,sample(actual_epoch,rx,delivery,hex));
        const double kp=82.5*500./4095.,kd=1638.5*5./4095.;
        const double bound=surface_research::static_loading_bound(d.position,0.,kp,kd,0.,cp,cv,age);
        // Original signed gate rejects before emitting a proposed target.
        surface_research::admit_static_loading(d.position,0.,kp,kd,0.,cp,cv,age);
        ++emitted;
        std::cout<<"{\"row\":"<<rows<<",\"now_ns\":"<<now<<",\"reference_a\":"<<d.reference_a
          <<",\"error\":"<<d.error<<",\"correction\":"<<d.correction<<",\"position\":"<<d.position
          <<",\"bound\":"<<bound<<",\"codes\":["<<code(d.position,-12.5,12.5,16)
          <<",2047,82,1638,2047]}\n";
      } catch(const std::exception& e) {
        candidate.withdraw(); failed=true;
        std::cout<<"{\"row\":"<<rows<<",\"now_ns\":"<<now<<",\"withdrawal\":true,\"reason\":\""<<e.what()<<"\"}\n";
        // A later valid sample cannot revive this source instance.
        bool rejected=false;
        try {candidate.update(now,planned,entry);} catch(const std::exception&) {rejected=true;}
        if(!rejected || !candidate.withdrawn()) throw std::runtime_error("withdrawal did not latch");
      }
    }
    if(!in.eof() || rows==0) throw std::runtime_error("malformed or empty input");
    std::cout<<"{\"summary\":true,\"rows\":"<<rows<<",\"emitted\":"<<emitted
      <<",\"default_off_exact\":true,\"withdrawn\":"<<(failed?"true":"false")
      <<",\"hardware_admission\":false}\n";
  } catch(const std::exception& e) { std::cerr<<e.what()<<'\n';return 1; }
}
