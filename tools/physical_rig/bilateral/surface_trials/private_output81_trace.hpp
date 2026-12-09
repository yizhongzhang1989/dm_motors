#pragma once
// Private-only acquisition/transaction trace. Fixed memory, no callback I/O.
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
namespace private_output81_trace {
struct Event { uint64_t wall, tid, kind, read, rx, tx, a, b; };
class Trace {
 public:
  static constexpr size_t capacity=131072;
  explicit Trace(size_t count=capacity):events_(count) {
    const char* domain=std::getenv("ROS_DOMAIN_ID");
    const char* local=std::getenv("ROS_LOCALHOST_ONLY");
    const char* path=std::getenv("DM_PRIVATE_OUTPUT81_TRACE");
    if(!domain || std::strcmp(domain,"209") || !local || std::strcmp(local,"1") ||
       !path || path[0]!='/' || count==0 || count>capacity)
      throw std::invalid_argument("Output81 diagnostic requires domain209/local1 and exclusive absolute trace path");
    fd_=::open(path,O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0600);
    if(fd_<0)throw std::runtime_error("Output81 diagnostic path unavailable");
  }
  ~Trace(){if(fd_>=0)::close(fd_);}
  void record(uint64_t kind,uint64_t read,uint64_t rx,uint64_t tx,uint64_t a,uint64_t b)noexcept {
    const size_t slot=next_.fetch_add(1,std::memory_order_relaxed);
    if(slot>=events_.size())return;
    timespec ts{};::clock_gettime(CLOCK_MONOTONIC,&ts);
    static thread_local const uint64_t tid=static_cast<uint64_t>(::syscall(SYS_gettid));
    events_[slot]={static_cast<uint64_t>(ts.tv_sec)*1000000000+static_cast<uint64_t>(ts.tv_nsec),tid,kind,read,rx,tx,a,b};
  }
  // Call only after all producer threads are joined.
  bool finish() {
    const size_t count=next_.load();FILE* out=::fdopen(fd_,"w");
    if(!out)throw std::runtime_error("Output81 trace fdopen failed");fd_=-1;
    std::fprintf(out,"index,wall,tid,kind,read,rx,tx,a,b\n");
    for(size_t i=0;i<count && i<events_.size();++i){const auto& e=events_[i];
      std::fprintf(out,"%zu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu\n",i,
        (unsigned long long)e.wall,(unsigned long long)e.tid,(unsigned long long)e.kind,
        (unsigned long long)e.read,(unsigned long long)e.rx,(unsigned long long)e.tx,
        (unsigned long long)e.a,(unsigned long long)e.b);}
    std::fprintf(out,"# total=%zu capacity=%zu overflow=%d\n",count,events_.size(),int(count>events_.size()));
    const bool bad=std::ferror(out);const int closed=std::fclose(out);
    if(bad || closed)throw std::runtime_error("Output81 trace write incomplete");
    return count<=events_.size();
  }
 private:
  std::vector<Event> events_;std::atomic<size_t> next_{0};int fd_{-1};
};
inline Trace* active=nullptr;
inline void record(uint64_t kind,uint64_t read=0,uint64_t rx=0,uint64_t tx=0,uint64_t a=0,uint64_t b=0)noexcept {
  if(active)active->record(kind,read,rx,tx,a,b);
}
template<class F>bool is81(const F& f)noexcept {
  return f.length==8 && f.data[0]==1 && f.data[1]==0 && f.data[2]==0x33 && f.data[3]==81;
}
inline int self_test(bool overflow) {
  try {Trace trace(4);for(uint64_t i=0;i<(overflow?5:4);++i)trace.record(1,i,100+i,90+i,2,3);
    return trace.finish()==!overflow?0:3;
  }catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return 2;}
}
}
