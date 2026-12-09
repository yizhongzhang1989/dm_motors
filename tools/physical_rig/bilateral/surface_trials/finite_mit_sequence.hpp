#pragma once
// Isolated execution experiment only; hardware use remains forbidden by caller.
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>
namespace dm_motor {
class FiniteMitSequence {
 public:
  static constexpr unsigned task_kind=8;
  void configure(std::vector<std::pair<int,int>> points) {
    if(points.empty() || points.size()>3000)throw std::invalid_argument("MIT sequence capacity");
    for(auto [kd,ff]:points){
      const int base=int(std::lround(2047.5+2.5*kd*5/4095.));
      if(kd<164||kd>491||ff<base-133||ff>base)throw std::invalid_argument("MIT sequence code bounds");
      for(double v:{-.1,.1})if(std::abs((-50/4095.-v)*kd*5/4095.+ff*20/4095.-10)>.8)
        throw std::invalid_argument("MIT sequence conditional torque bound");
    }
    points_=std::move(points);index_=0;epoch_=-1;last_=-1;
  }
  bool configured()const{return !points_.empty();}
  double duration()const{return points_.size()*.002;}
  void arm(){index_=0;epoch_=-1;last_=-1;}
  bool complete()const{return index_==points_.size();}
  size_t index()const{return index_;}
  std::pair<int,int> next(double now){
    if(!std::isfinite(now)||!configured()||complete())throw std::runtime_error("Invalid MIT sequence state");
    if(epoch_<0)epoch_=now;
    const double due=epoch_+index_*.002;
    if((last_>=0&&(now<=last_||now-last_>.004))||now<due-.001||now>due+.004)
      throw std::runtime_error("MIT sequence control deadline exceeded; explicit STOP required");
    last_=now;return points_[index_++];
  }
 private:
  std::vector<std::pair<int,int>>points_;
  size_t index_{0};double epoch_{-1},last_{-1};
};
}
