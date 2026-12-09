#pragma once
// Private timing diagnostic. Fixed preallocated memory; disk I/O only before
// node construction and after all BusNode threads have been stopped.
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <stdexcept>
#include <string>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
#include <vector>

namespace onset_broker_trace {
struct Event { uint64_t wall, cpu, tid, kind, sequence, auxiliary; };
class Trace {
 public:
  static constexpr size_t capacity = 1000000;
  explicit Trace(const char* path) : path_(path), events_(capacity) {
    const char* domain=std::getenv("ROS_DOMAIN_ID");
    if(!domain || std::strcmp(domain,"209") || path_.empty() || path_[0]!='/')
      throw std::invalid_argument("Broker timing trace is restricted to private ROS domain209 and an absolute output path");
    fd_=::open(path, O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0600);
    if(fd_<0)throw std::runtime_error("Cannot exclusively create private timing trace");
  }
  ~Trace(){if(fd_>=0)::close(fd_);}
  void record(uint64_t kind,uint64_t sequence,uint64_t auxiliary) noexcept {
    timespec wall{},cpu{};
    ::clock_gettime(CLOCK_MONOTONIC,&wall);::clock_gettime(CLOCK_THREAD_CPUTIME_ID,&cpu);
    static thread_local const uint64_t tid=uint64_t(::syscall(SYS_gettid));
    const size_t slot=next_.fetch_add(1,std::memory_order_relaxed);
    if(slot<capacity)events_[slot]={uint64_t(wall.tv_sec)*1000000000+uint64_t(wall.tv_nsec),
      uint64_t(cpu.tv_sec)*1000000000+uint64_t(cpu.tv_nsec),tid,kind,sequence,auxiliary};
  }
  void finish() {
    const size_t count=next_.load();
    FILE* out=::fdopen(fd_,"w");if(!out)throw std::runtime_error("Trace fdopen failed");fd_=-1;
    std::fprintf(out,"index,wall,cpu,tid,kind,sequence,auxiliary\n");
    for(size_t i=0;i<std::min(count,capacity);++i){const auto& e=events_[i];
      std::fprintf(out,"%zu,%llu,%llu,%llu,%llu,%llu,%llu\n",i,
        (unsigned long long)e.wall,(unsigned long long)e.cpu,(unsigned long long)e.tid,
        (unsigned long long)e.kind,(unsigned long long)e.sequence,(unsigned long long)e.auxiliary);}
    const bool failed=std::ferror(out);const int closed=std::fclose(out);
    if(failed || closed || count>capacity)throw std::runtime_error("Incomplete or overflowed private broker timing trace");
    std::fprintf(stderr,"PRIVATE_BROKER_TRACE records=%zu capacity=%zu complete=1\n",count,capacity);
  }
 private:
  std::string path_;
  std::vector<Event> events_;
  std::atomic<size_t> next_{0};
  int fd_{-1};
};
inline Trace* active=nullptr;
inline std::unique_ptr<Trace> setup(){
  const char* path=std::getenv("DM_PRIVATE_BROKER_TRACE");
  if(!path)return {};
  auto trace=std::make_unique<Trace>(path);active=trace.get();return trace;
}
inline void record(uint64_t kind,uint64_t sequence=0,uint64_t auxiliary=0) noexcept {
  if(active)active->record(kind,sequence,auxiliary);
}
class Scope {
 public:
  Scope(uint64_t begin, uint64_t end, uint64_t sequence=0, uint64_t auxiliary=0)
      : end_(end), sequence_(sequence), auxiliary_(auxiliary) {
    record(begin,sequence,auxiliary);
  }
  ~Scope(){record(end_,sequence_,auxiliary_);}
 private:
  uint64_t end_,sequence_,auxiliary_;
};
} // namespace onset_broker_trace
