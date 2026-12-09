#pragma once
// Domain209 diagnostic only. Fixed storage; no file I/O or locks in record().
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <stdexcept>
#include <sys/syscall.h>
#include <thread>
#include <time.h>
#include <unistd.h>
#include <vector>
namespace private_publication_trace {
struct Event { uint64_t wall,cpu,tid,kind,variant,id,rx,tx,a,b; };
class Trace {
 public:
  static constexpr size_t capacity=1048576;
  explicit Trace(size_t count=capacity):events_(count) {
    const char* domain=std::getenv("ROS_DOMAIN_ID");
    const char* local=std::getenv("ROS_LOCALHOST_ONLY");
    const char* path=std::getenv("DM_PRIVATE_PUBLICATION_TRACE");
    if(!domain || std::strcmp(domain,"209") || !local || std::strcmp(local,"1") ||
       !path || path[0]!='/' || count==0 || count>capacity)
      throw std::invalid_argument("Publication diagnostic requires domain209/local1 and exclusive absolute trace path");
    fd_=::open(path,O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0600);
    if(fd_<0)throw std::runtime_error("Publication diagnostic path unavailable");
  }
  ~Trace(){if(fd_>=0)::close(fd_);}
  void record(uint64_t kind,uint64_t variant,uint64_t id,uint64_t rx,uint64_t tx,uint64_t a,uint64_t b)noexcept {
    const size_t slot=next_.fetch_add(1,std::memory_order_relaxed);
    if(slot>=events_.size())return;
    timespec wall{},cpu{};::clock_gettime(CLOCK_MONOTONIC,&wall);::clock_gettime(CLOCK_THREAD_CPUTIME_ID,&cpu);
    static thread_local const uint64_t tid=static_cast<uint64_t>(::syscall(SYS_gettid));
    events_[slot]={static_cast<uint64_t>(wall.tv_sec)*1000000000+static_cast<uint64_t>(wall.tv_nsec),
      static_cast<uint64_t>(cpu.tv_sec)*1000000000+static_cast<uint64_t>(cpu.tv_nsec),tid,kind,variant,id,rx,tx,a,b};
  }
  // Only after all writers have joined. Overflow invalidates the diagnostic.
  bool finish() {
    const size_t count=next_.load();FILE* out=::fdopen(fd_,"w");
    if(!out)throw std::runtime_error("Publication trace fdopen failed");
    fd_=-1;
    std::fprintf(out,"index,wall,cpu,tid,kind,variant,id,rx,tx,a,b\n");
    for(size_t i=0;i<count && i<events_.size();++i){const auto& e=events_[i];
      std::fprintf(out,"%zu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu\n",i,
        (unsigned long long)e.wall,(unsigned long long)e.cpu,(unsigned long long)e.tid,
        (unsigned long long)e.kind,(unsigned long long)e.variant,(unsigned long long)e.id,
        (unsigned long long)e.rx,(unsigned long long)e.tx,(unsigned long long)e.a,(unsigned long long)e.b);}
    std::fprintf(out,"# total=%zu capacity=%zu overflow=%d\n",count,events_.size(),int(count>events_.size()));
    const bool bad=std::ferror(out);const int closed=std::fclose(out);
    if(bad || closed)throw std::runtime_error("Publication trace write incomplete");
    return count<=events_.size();
  }
 private:
  std::vector<Event> events_;std::atomic<size_t> next_{0};int fd_{-1};
};
inline Trace* active=nullptr;
inline void record(uint64_t kind,uint64_t variant=99,uint64_t id=0,uint64_t rx=0,uint64_t tx=0,uint64_t a=0,uint64_t b=0)noexcept {
  if(active)active->record(kind,variant,id,rx,tx,a,b);
}
inline int self_test(int mode) {
  try {
    if(mode==2){Trace trace(128);std::thread a([&]{for(uint64_t i=0;i<64;++i)trace.record(1,5,i,100+i,90+i,2,3);});
      std::thread b([&]{for(uint64_t i=64;i<128;++i)trace.record(1,5,i,100+i,90+i,2,3);});a.join();b.join();return trace.finish()?0:3;}
    Trace trace(4);for(uint64_t i=0;i<(mode==1?5:4);++i)trace.record(1,5,i,100+i,90+i,2,3);
    return trace.finish()==(mode!=1)?0:3;
  }catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return 2;}
}
}
