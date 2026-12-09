#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <ctime>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace loaded_io_diagnostic {
// One main-thread, preallocated, finite capture. No file I/O in record().
// Loaded trace starts once on the exact configured source; it never sends,
// waits, changes commands, or changes a control guard. Parser timestamps keep
// their existing meaning; all memory is allocated before the bus opens.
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
class Trace {
  std::vector<Row> rows_;
  std::string path_,source_;
  uint64_t duration_{};
  uint64_t started_{},deadline_{},seen_{},dropped_{},clock_errors_{};
  size_t used_{};
public:
  void configure(const std::string& path,const std::string& source,size_t capacity=655360,uint64_t duration_ns=45000000000ULL) {
    if(path.empty() && source.empty())return;
    if(path.empty() || source.empty() || source.size()>80 || source.find_first_of(" \t\r\n")!=std::string::npos)
      throw std::invalid_argument("Exact loaded source and output must be supplied together");
    if(!path_.empty() || path[0]!='/' || !capacity || capacity>655360 || !duration_ns || duration_ns>45000000000ULL)
      throw std::invalid_argument("Finite absolute diagnostic output and fixed resource limits required");
    std::ifstream existing(path,std::ios::binary);
    if(existing.good())throw std::invalid_argument("Diagnostic output already exists");
    rows_.resize(capacity);path_=path;source_=source;duration_=duration_ns;
  }
  bool enabled()const noexcept{return !path_.empty();}
  bool collecting(uint64_t now)const noexcept{return enabled()&&now&&now<=deadline_;}
  bool started()const noexcept{return started_!=0;}
  bool trigger(const std::string& source,uint64_t last_c_frame_ns)noexcept {
    if(!enabled() || started_ || source!=source_)return false;
    const auto n=clock_ns(CLOCK_MONOTONIC),c=clock_ns(CLOCK_THREAD_CPUTIME_ID);
    if(!n || !c){++clock_errors_;return false;}
    started_=n;deadline_=n+duration_;
    record(Row{0,8,n,n,c,c,3,last_c_frame_ns,1,0});return true;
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
    const std::array<uint64_t,10> header{0x3735364f49594c42ULL,2,sizeof(Row),used_,seen_,dropped_,clock_errors_,started_,deadline_,clock_ns(CLOCK_MONOTONIC)};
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
    if(!trace.started()){trace_=nullptr;return;}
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
} // namespace loaded_io_diagnostic
