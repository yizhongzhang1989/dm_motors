#pragma once
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
namespace surface_research {
// Optional bounded diagnostic, mirroring the existing TimingTrace lifecycle.
// Recording does no allocation or disk IO. Dropped evidence disqualifies the
// offline replay; it does not change motor commands or controller state.
class BinPositionTrace {
 public:
  struct Record {
    int event{0},axis{0}; // 0 reset, 1 accepted observation.
    unsigned phase{0};
    uint64_t epoch{0},sequence{0};
    double host_time{0},time{0},position{0},velocity{0},estimated{0};
  };
  BinPositionTrace(const std::string&path,size_t capacity):file_(nullptr,&std::fclose),capacity_(capacity){
    if(path.empty()||capacity==0||capacity>2000000)throw std::invalid_argument("Invalid bin trace path/capacity");
    file_.reset(std::fopen(path.c_str(),"wx"));
    if(!file_)throw std::runtime_error("Cannot create bin trace: "+std::string(std::strerror(errno)));
    rows_.resize(capacity);rows_.clear();
  }
  ~BinPositionTrace(){flush();}
  void record(const Record&r)noexcept{
    if(!file_||rows_.size()==capacity_){++dropped_;return;}rows_.push_back(r);
  }
  bool flush()noexcept{
    if(!file_)return saved_;
    auto*f=file_.get();bool ok=std::fprintf(f,"event,epoch,axis,phase,host_time,time,position,velocity,estimated,sequence\n")>=0;
    for(const auto&r:rows_){
      if(std::fprintf(f,"%d,%llu,%d,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%llu\n",r.event,
          static_cast<unsigned long long>(r.epoch),r.axis,r.phase,r.host_time,r.time,r.position,r.velocity,r.estimated,
          static_cast<unsigned long long>(r.sequence))<0){ok=false;break;}
    }
    ok=(std::fprintf(f,"# rows=%zu dropped=%llu capacity=%zu clock=steady_seconds\n",rows_.size(),
      static_cast<unsigned long long>(dropped_),capacity_)>=0)&&ok;
    ok=(std::fclose(file_.release())==0)&&ok;saved_=ok;return saved_;
  }
 private:
  std::unique_ptr<std::FILE,decltype(&std::fclose)>file_;
  std::vector<Record>rows_;size_t capacity_;uint64_t dropped_{0};bool saved_{false};
};
}
