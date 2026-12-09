#include "ac_moving_coast_policy.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
#include <vector>
#include <string>
#include <algorithm>

// Offline recorded-consumer replay; never sends commands or opens hardware.
int main(int argc, char **argv)
{
  try {
    if(argc!=3)throw std::invalid_argument("Usage: replay CSV POLL_PHASE_NS");
    const auto phase=std::stoll(argv[2]);
    if(phase!=0 && phase!=1000000)throw std::invalid_argument("Unselected poll phase");
    struct Row {unsigned axis;ac_moving_coast::Sample sample;};
    std::vector<Row> rows;std::ifstream input(argv[1]);std::string line;
    if(!std::getline(input,line)||line!="axis,acquired_ns,delivered_ns,code,status")
      throw std::invalid_argument("Wrong replay header");
    while(std::getline(input,line)) {
      std::replace(line.begin(),line.end(),',',' ');std::istringstream s(line);Row r{};
      if(!(s>>r.axis>>r.sample.acquired>>r.sample.delivered>>r.sample.position>>r.sample.status))
        throw std::invalid_argument("Wrong replay sample");
      rows.push_back(r);
    }
    if(rows.empty()||!std::is_sorted(rows.begin(),rows.end(),[](auto&a,auto&b){return a.sample.delivered<b.sample.delivered;}))
      throw std::invalid_argument("Missing or reordered delivery stream");
    ac_moving_coast::Policy policy(0);size_t i=0,steps=0;
    std::vector<ac_moving_coast::Time> decisions;
    for(auto t=ac_moving_coast::first_elapsed+phase;t<=ac_moving_coast::last_elapsed;t+=2000000)decisions.push_back(t);
    if(decisions.back()!=ac_moving_coast::last_elapsed)decisions.push_back(ac_moving_coast::last_elapsed);
    for(auto now:decisions) {
      while(i<rows.size()&&rows[i].sample.delivered<=now) {policy.observe(rows[i].axis,rows[i].sample,now);++i;}
      ++steps;auto d=policy.decide(now,true);if(d.kind==ac_moving_coast::Kind::None)continue;
      std::cout<<"{\"kind\":"<<int(d.kind)<<",\"decision_ns\":"<<d.at<<",\"poll_phase_ns\":"<<phase<<",\"decision_steps\":"<<steps<<",\"consumed\":"<<i<<",\"bins\":[";
      for(size_t a=0;a<2;++a){if(a)std::cout<<',';std::cout<<'['<<d.evidence.directed_bins[a][0]<<','<<d.evidence.directed_bins[a][1]<<']';}
      std::cout<<"],\"counts\":[";
      for(size_t a=0;a<2;++a){if(a)std::cout<<',';std::cout<<'['<<d.evidence.counts[a][0]<<','<<d.evidence.counts[a][1]<<']';}
      std::cout<<"],\"hardware_admission\":false}\n";return 0;
    }
    throw std::runtime_error("Missing bounded moving/fallback decision");
  }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
}
