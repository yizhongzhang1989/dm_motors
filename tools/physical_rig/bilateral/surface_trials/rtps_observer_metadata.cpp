// Capture received RTPS HEARTBEAT/GAP metadata in an independent observer.
// Delegate unchanged messages to the installed Fast DDS 2.6.12 implementation.
#include <fastdds/rtps/messages/MessageReceiver.h>
#include <fastdds/rtps/messages/RTPS_messages.h>
#include <fastdds/rtps/common/CDRMessage_t.h>
#include <atomic>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
namespace {
struct Config {bool all;unsigned char prefix[12];const char* directory;};
const Config& config() {
  static const Config result=[] {
    Config result{};const char* domain=std::getenv("ROS_DOMAIN_ID");
    const char* prefix=std::getenv("DM_RTPS_SOURCE_PREFIX");result.directory=std::getenv("DM_RTPS_METADATA_DIR");
    if(!domain || !prefix || !result.directory || result.directory[0]!='/') {_exit(125);}
    if(!std::strcmp(domain,"0")) {
      char exe[4096];ssize_t n=readlink("/proc/self/exe",exe,sizeof(exe)-1);if(n<1) {_exit(125);}exe[n]=0;
      const char* name=std::strrchr(exe,'/');if(!name) {_exit(125);}++name;
      // These two frozen programs only subscribe; never preload a live driver.
      if(std::strcmp(name,"delivery_probe") && std::strcmp(name,"route_probe")) {_exit(125);}
    } else if(std::strcmp(domain,"209")) {_exit(125);}
    result.all=!std::strcmp(domain,"209") && !std::strcmp(prefix,"*");
    if(!result.all) {
      if(std::strlen(prefix)!=24) {_exit(125);}
      for(unsigned i=0;i<12;++i) {
        auto digit=[](char c)->int {return c>='0'&&c<='9'?c-'0':c>='a'&&c<='f'?c-'a'+10:-1;};
        int hi=digit(prefix[2*i]),lo=digit(prefix[2*i+1]);if(hi<0||lo<0) {_exit(125);}
        result.prefix[i]=static_cast<unsigned char>(16*hi+lo);
      }
    }
    return result;
  }();return result;
}
struct Row {uint64_t time;uint32_t kind,tid,flags,length,size;unsigned char prefix[12],data[64];};
constexpr size_t capacity=65536;Row rows[capacity];std::atomic<size_t> count{0};
using namespace eprosima::fastrtps::rtps;
void capture(unsigned kind,const unsigned char* prefix,const unsigned char* data,
             unsigned flags,unsigned length) {
  const auto& c=config();if(!c.all && std::memcmp(prefix,c.prefix,12)) {return;}
  Row row{};timespec ts{};if(clock_gettime(CLOCK_MONOTONIC,&ts)) {_exit(125);}
  row.time=static_cast<uint64_t>(ts.tv_sec)*1000000000ULL+ts.tv_nsec;
  row.kind=kind;row.tid=static_cast<uint32_t>(syscall(SYS_gettid));row.flags=flags;
  row.length=length;row.size=std::min<uint32_t>(64,length);
  std::memcpy(row.prefix,prefix,12);std::memcpy(row.data,data,row.size);
  size_t i=count.fetch_add(1);if(i<capacity) {rows[i]=row;}
}
// Read the public CDR input only. Never access receiver members or its mutex:
// their private layout is not a stable installed-library ABI.
void capture_packet(const CDRMessage_t* msg) {
  if(!msg || !msg->buffer || msg->length<20 || msg->length>msg->max_size) {return;}
  const auto* data=msg->buffer;
  if(std::memcmp(data,"RTPS",4)) {return;}
  unsigned char prefix[12];std::memcpy(prefix,data+8,12);
  for(uint32_t offset=20;offset+4<=msg->length;) {
    const unsigned kind=data[offset],flags=data[offset+1];
    unsigned length=(flags&1)?data[offset+2]+256u*data[offset+3]:256u*data[offset+2]+data[offset+3];
    const unsigned remaining=msg->length-offset-4;
    // INFO_TS with invalidate flag is the one zero-length exception.
    if(!length && !(kind==9 && (flags&2))) {length=remaining;}
    if(length>remaining) {return;}
    const auto* body=data+offset+4;
    if(kind==12 && length>=20) {std::memcpy(prefix,body+8,12);} // INFO_SRC
    if(kind==7 || kind==8) {capture(kind,prefix,body,flags,length);}
    offset+=4+length;
  }
}
template<class Fn> Fn next(const char* name) {
  config();void* function=dlsym(RTLD_NEXT,name);if(!function) {_exit(125);}
  return reinterpret_cast<Fn>(function);
}
__attribute__((destructor)) void dump() {
  const size_t n=count.load();if(!n) {return;}const auto& c=config();char path[4096];
  if(std::snprintf(path,sizeof(path),"%s/%d.csv",c.directory,getpid())>=static_cast<int>(sizeof(path))) {_exit(125);}
  FILE* file=std::fopen(path,"wx");if(!file) {_exit(125);}
  std::fprintf(file,"kind,tid,host_ns,flags,length,size,prefix,body\n");
  for(size_t i=0;i<n&&i<capacity;++i) {
    const auto& r=rows[i];std::fprintf(file,"%u,%u,%llu,%u,%u,%u,",r.kind,r.tid,
      static_cast<unsigned long long>(r.time),r.flags,r.length,r.size);
    for(auto byte:r.prefix) {std::fprintf(file,"%02x",byte);}std::fputc(',',file);
    for(unsigned j=0;j<r.size;++j) {std::fprintf(file,"%02x",r.data[j]);}std::fputc('\n',file);
  }
  std::fprintf(file,"# count=%zu overflow=%d\n",n,n>capacity);
  bool failed=std::ferror(file);failed=std::fclose(file)!=0 || failed;if(failed||n>capacity) {_exit(125);}
}
}
namespace eprosima {namespace fastrtps {namespace rtps {
void MessageReceiver::processCDRMsg(const Locator_t& source,const Locator_t& reception,CDRMessage_t* message) {
  using Fn=void(*)(MessageReceiver*,const Locator_t&,const Locator_t&,CDRMessage_t*);
  static auto function=next<Fn>("_ZN8eprosima8fastrtps4rtps15MessageReceiver13processCDRMsgERKNS1_9Locator_tES5_PNS1_12CDRMessage_tE");
  capture_packet(message);
  function(this,source,reception,message);
}
}}}
