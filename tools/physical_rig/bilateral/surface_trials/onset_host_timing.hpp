#pragma once
#include "c_onset_probe.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <stdexcept>
#include <vector>

// Offline scheduling stress fixture. Measured host events are rounded upward
// to the 31.25 us integration grid and repeated with the recorded source period.
// Device transit and feedback transit remain separate model parameters.
struct OnsetHostTiming {
  struct Decision { int offset, feedback_age; };
  struct Send { int tick, axis, source, feedback_age; };
  bool enabled{false};
  std::vector<Decision> decisions;
  std::vector<Send> sends;
  size_t next_send{0};
  explicit OnsetHostTiming(const YAML::Node& config) {
    if (!config["host_timing"]) return;
    enabled=true;
    const auto doc=YAML::LoadFile(config["host_timing"].as<std::string>());
    if (doc["schema"].as<int>()!=1 || doc["grid_ns"].as<int>()!=31250)
      throw std::invalid_argument("Selected host timing schema/grid");
    for (const auto& row:doc["decisions"]) {
      const auto v=row.as<std::vector<int>>();
      if(v.size()!=2 || v[0]<0 || v[0]>32 || v[1]<0 || v[1]>=640)
        throw std::invalid_argument("Source decision timing bounds");
      decisions.push_back({v[0],v[1]});
    }
    if(decisions.empty())throw std::invalid_argument("Empty host timing");
    const int count=decisions.size();
    for(int base=0;base<c_onset_probe::maximum_ticks;base+=count) {
      for(const auto& row:doc["sends"]) {
        const auto v=row.as<std::vector<int>>();
        if(v.size()!=4 || v[0]<0 || (v[1]!=1 && v[1]!=3) || v[2]<0 || v[2]>=count || v[3]<0 || v[3]>=640)
          throw std::invalid_argument("Host send timing bounds");
        if(base+v[2]>=c_onset_probe::maximum_ticks)continue;
        const int time=base*64+v[0],source=base+v[2];
        if(time<decision_tick(source))throw std::invalid_argument("Send precedes source decision");
        sends.push_back({time,v[1]==1?0:1,source,v[3]});
      }
    }
    std::stable_sort(sends.begin(),sends.end(),[](auto a,auto b){return a.tick<b.tick;});
    std::array<int,2> previous{{-1,-1}};
    for(const auto& event:sends) {
      if(event.source<previous[event.axis])throw std::invalid_argument("Periodic fixture reorders source lineage");
      previous[event.axis]=event.source;
    }
  }
  int decision_tick(int index) const {
    return index*64+(enabled?decisions.at(index%decisions.size()).offset:0);
  }
  int feedback_age(int index) const {return decisions.at(index%decisions.size()).feedback_age;}
};
