#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <ctime>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace physical_io_diagnostic {
// One main-thread, preallocated, finite capture. No file I/O in record().
// RX timestamps retain the original transport parser's semantics.
struct Row {
  uint64_t sequence, kind, begin, end, cpu_begin, cpu_end;
  uint64_t id, frame_ns, count, data;
};
static_assert(sizeof(Row)==80,"Stable ten-u64 diagnostic layout");
inline uint64_t clock_ns(clockid_t clock) noexcept {
  timespec t{};
  if(clock_gettime(clock,&t)!=0)return 0;
  return uint64_t(t.tv_sec)*1000000000ULL+uint64_t(t.tv_nsec);
}
inline bool disabled_tx(unsigned id,unsigned length,const uint8_t* d) noexcept {
  if(length!=8)return false;
  for(unsigned axis=1;axis<=3;++axis)for(unsigned mode=0;mode<4;++mode)
    if(id==axis+256*mode && std::all_of(d,d+7,[](uint8_t x){return x==255;}) && d[7]==253)return true;
  if(id!=2047 || d[0]<1 || d[0]>3 || d[1]!=0)return false;
  if(d[2]==204)return std::all_of(d+3,d+8,[](uint8_t x){return x==0;});
  if(d[2]==51) {
    constexpr std::array<unsigned,9> read_ids{7,9,10,21,22,23,32,80,81};
    return std::find(read_ids.begin(),read_ids.end(),d[3])!=read_ids.end() &&
      std::all_of(d+4,d+8,[](uint8_t x){return x==0;});
  }
  if(d[2]==85 && d[3]==9) {
    const uint32_t value=uint32_t(d[4])|(uint32_t(d[5])<<8)|(uint32_t(d[6])<<16)|(uint32_t(d[7])<<24);
    return value==(d[0]==1?4000U:d[0]==2?1000U:2000U);
  }
  return false;
}
class Trace {
  std::vector<Row> rows_;
  std::string path_;
  uint64_t started_{},deadline_{},seen_{},dropped_{},clock_errors_{};
  size_t used_{};
public:
  void configure(const std::string& path,size_t capacity=655360,uint64_t duration_ns=45000000000ULL) {
    if(path.empty())return;
    if(!path_.empty() || path[0]!='/' || !capacity || capacity>655360 || !duration_ns || duration_ns>45000000000ULL)
      throw std::invalid_argument("Finite absolute diagnostic output and fixed resource limits required");
    std::ifstream existing(path,std::ios::binary);
    if(existing.good())throw std::invalid_argument("Diagnostic output already exists");
    rows_.resize(capacity);path_=path;started_=clock_ns(CLOCK_MONOTONIC);deadline_=started_+duration_ns;
    if(!started_)throw std::runtime_error("Diagnostic monotonic clock unavailable");
  }
  bool enabled()const noexcept{return !path_.empty();}
  bool collecting(uint64_t now)const noexcept{return enabled()&&now&&now<=deadline_;}
  void check_tx(unsigned id,unsigned length,const uint8_t* data)const {
    if(enabled()&&!disabled_tx(id,length,data))throw std::runtime_error("Disabled-only IO diagnostic forbids active or unbound output");
  }
  void record(Row row)noexcept {
    if(!collecting(row.end))return;
    ++seen_;
    if(!row.begin || row.end<row.begin || !row.cpu_begin || row.cpu_end<row.cpu_begin)++clock_errors_;
    if(used_==rows_.size()){++dropped_;return;}
    row.sequence=used_+1;rows_[used_++]=row;
  }
  void dump()const {
    if(!enabled())return;
    std::ofstream out(path_,std::ios::binary|std::ios::out);
    if(!out)throw std::runtime_error("Cannot write finite IO diagnostic");
    const std::array<uint64_t,10> header{0x3235364f49594c42ULL,1,sizeof(Row),used_,seen_,dropped_,clock_errors_,started_,deadline_,clock_ns(CLOCK_MONOTONIC)};
    out.write(reinterpret_cast<const char*>(header.data()),sizeof(header));
    out.write(reinterpret_cast<const char*>(rows_.data()),used_*sizeof(Row));out.close();
    if(!out)throw std::runtime_error("Incomplete IO diagnostic write");
  }
  size_t used()const noexcept{return used_;}
  uint64_t dropped()const noexcept{return dropped_;}
  uint64_t deadline()const noexcept{return deadline_;}
};
class Span {
  Trace* trace_;
  Row row_{};
public:
  Span(Trace& trace,uint64_t kind,uint64_t id=0,uint64_t frame_ns=0,uint64_t data=0)noexcept:trace_(&trace) {
    if(!trace.enabled()){trace_=nullptr;return;}
    row_.begin=clock_ns(CLOCK_MONOTONIC);
    if(!trace.collecting(row_.begin)){trace_=nullptr;return;}
    row_.cpu_begin=clock_ns(CLOCK_THREAD_CPUTIME_ID);row_.kind=kind;row_.id=id;row_.frame_ns=frame_ns;row_.data=data;
  }
  Span(const Span&)=delete;Span&operator=(const Span&)=delete;
  void finish(uint64_t count=0)noexcept {
    if(!trace_)return;
    row_.cpu_end=clock_ns(CLOCK_THREAD_CPUTIME_ID);row_.end=clock_ns(CLOCK_MONOTONIC);row_.count=count;
    trace_->record(row_);trace_=nullptr;
  }
  ~Span(){finish();}
};
} // namespace physical_io_diagnostic
