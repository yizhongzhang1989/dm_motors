// Private-domain-only interposition of exported Fast DDS 2.6.12 timer methods.
// Diagnostic timing, never a runtime fix. No I/O inside an observed call.
#include <fastdds/rtps/writer/StatefulWriter.h>
#include <atomic>
#include <rcl/publisher.h>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

namespace {
struct Row {
  int kind, tid;
  uintptr_t object;
  uint64_t before, after, cpu_before, cpu_after;
  unsigned flags;
  uint8_t guid[16];
  char topic[128];
};
constexpr size_t capacity = 65536;
Row rows[capacity];
std::atomic<size_t> count{0};
std::atomic<int> active_events{0};
uint64_t clock_ns(clockid_t clock) {
  timespec ts{}; if (clock_gettime(clock, &ts)) {_exit(125);}
  return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + ts.tv_nsec;
}
void check_private() {
  const char * domain = std::getenv("ROS_DOMAIN_ID");
  const char * directory = std::getenv("DM_PRIVATE_TIMING_DIR");
  if (!domain || std::strcmp(domain, "209") || !directory || directory[0] != '/') {_exit(125);}
}
template<class Fn> Fn next(const char * name) {
  check_private();
  void * result = dlsym(RTLD_NEXT, name);
  if (!result) {_exit(125);}
  return reinterpret_cast<Fn>(result);
}
Row begin(int kind, void * object, unsigned flags, bool writer = false) {
  Row row{}; row.kind = kind; row.tid = static_cast<int>(syscall(SYS_gettid));
  row.object = reinterpret_cast<uintptr_t>(object); row.flags = flags;
  if (writer) {
    const auto & guid = static_cast<eprosima::fastrtps::rtps::StatefulWriter*>(object)->getGuid();
    std::memcpy(row.guid, guid.guidPrefix.value, 12);
    std::memcpy(row.guid + 12, guid.entityId.value, 4);
  }
  row.cpu_before = clock_ns(CLOCK_THREAD_CPUTIME_ID); row.before = clock_ns(CLOCK_MONOTONIC);
  return row;
}
void end(Row row) {
  row.after = clock_ns(CLOCK_MONOTONIC); row.cpu_after = clock_ns(CLOCK_THREAD_CPUTIME_ID);
  const auto i = count.fetch_add(1); if (i < capacity) {rows[i] = row;}
}
__attribute__((destructor)) void dump() {
  if (!count.load()) {return;}
  check_private(); char path[4096];
  if (std::snprintf(path, sizeof(path), "%s/%d.csv", std::getenv("DM_PRIVATE_TIMING_DIR"), getpid()) >=
    static_cast<int>(sizeof(path))) {_exit(125);}
  FILE * file = std::fopen(path, "wx"); if (!file) {_exit(125);}
  std::fprintf(file, "kind,tid,object,before_ns,after_ns,cpu_before_ns,cpu_after_ns,flags,guid,topic\n");
  const size_t n = count.load();
  for (size_t i = 0; i < n && i < capacity; ++i) {
    const auto & r = rows[i];
    std::fprintf(file, "%d,%d,%llu,%llu,%llu,%llu,%llu,%u,", r.kind, r.tid,
      static_cast<unsigned long long>(r.object), static_cast<unsigned long long>(r.before),
      static_cast<unsigned long long>(r.after), static_cast<unsigned long long>(r.cpu_before),
      static_cast<unsigned long long>(r.cpu_after), r.flags);
    for (auto v : r.guid) {std::fprintf(file, "%02x", v);}
    std::fprintf(file, ",%s\n", r.topic);
  }
  std::fprintf(file, "# count=%zu overflow=%d active_events=%d\n", n, n>capacity, active_events.load());
  const bool failed = std::ferror(file) || std::fclose(file) != 0;
  if (failed || n>capacity || active_events.load()) {_exit(125);}
}
} // namespace

extern "C" void event_service(void * self)
  asm("_ZN8eprosima8fastrtps4rtps13ResourceEvent13event_serviceEv");
extern "C" void event_service(void * self) {
  using Fn = void (*)(void *);
  static auto fn = next<Fn>("_ZN8eprosima8fastrtps4rtps13ResourceEvent13event_serviceEv");
  active_events.fetch_add(1); auto row = begin(1, self, 0); fn(self); end(row); active_events.fetch_sub(1);
}
extern "C" void announcement(void * self, bool changed, bool dispose, void * params)
  asm("_ZN8eprosima8fastrtps4rtps9PDPSimple24announceParticipantStateEbbRNS1_11WriteParamsE");
extern "C" void announcement(void * self, bool changed, bool dispose, void * params) {
  using Fn = void (*)(void *, bool, bool, void *);
  static auto fn = next<Fn>("_ZN8eprosima8fastrtps4rtps9PDPSimple24announceParticipantStateEbbRNS1_11WriteParamsE");
  auto row = begin(2, self, changed | (dispose << 1)); fn(self, changed, dispose, params); end(row);
}
extern "C" bool heartbeat(void * self, bool final, bool liveliness)
  asm("_ZN8eprosima8fastrtps4rtps14StatefulWriter23send_periodic_heartbeatEbb");
extern "C" bool heartbeat(void * self, bool final, bool liveliness) {
  using Fn = bool (*)(void *, bool, bool);
  static auto fn = next<Fn>("_ZN8eprosima8fastrtps4rtps14StatefulWriter23send_periodic_heartbeatEbb");
  auto row = begin(3, self, final | (liveliness << 1), true); bool result = fn(self, final, liveliness);
  end(row); return result;
}
extern "C" void nack(void * self)
  asm("_ZN8eprosima8fastrtps4rtps14StatefulWriter21perform_nack_responseEv");
extern "C" void nack(void * self) {
  using Fn = void (*)(void *);
  static auto fn = next<Fn>("_ZN8eprosima8fastrtps4rtps14StatefulWriter21perform_nack_responseEv");
  auto row = begin(4, self, 0, true); fn(self); end(row);
}

// Public C ABI, private domain209 only. Preserve every argument/return code.
// Keep all native publication intervals and other calls slower than1ms.
extern "C" rcl_ret_t rcl_publish(const rcl_publisher_t* publisher,
  const void* message, rmw_publisher_allocation_t* allocation) {
  using Fn = rcl_ret_t (*)(const rcl_publisher_t*, const void*, rmw_publisher_allocation_t*);
  static auto fn = next<Fn>("rcl_publish");
  auto row = begin(5, const_cast<rcl_publisher_t*>(publisher), 0);
  const auto result = fn(publisher, message, allocation);
  row.after = clock_ns(CLOCK_MONOTONIC); row.cpu_after = clock_ns(CLOCK_THREAD_CPUTIME_ID);
  const char* topic = rcl_publisher_get_topic_name(publisher);
  if (row.after-row.before >= 1000000ULL || (topic && std::strstr(topic,"position_observation"))) {
    if (topic) {std::snprintf(row.topic, sizeof(row.topic), "%s", topic);}
    row.flags = static_cast<unsigned>(result);
    const auto i=count.fetch_add(1); if(i<capacity) {rows[i]=row;}
  }
  return result;
}
