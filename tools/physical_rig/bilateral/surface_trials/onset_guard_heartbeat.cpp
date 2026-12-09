// Linux shared-memory liveness for one guardian and a read-only source.
// Created before READY; the immutable header is never modified after publication.
#include <atomic>
#include <cstdint>
#include <cstddef>
#include <new>
#include <cerrno>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace {
constexpr std::size_t bytes = 4096;
constexpr std::uint64_t magic = 0x444d484541525431ULL;
struct Header {
  std::uint64_t magic_value, version, pid, start;
  std::atomic<std::uint64_t> checked_ns;
};
static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
static_assert(offsetof(Header, checked_ns) == 32);
struct Handle {
  Header* header;
  std::uint64_t pid, start;
  bool writer;
};
bool valid(const Handle* h) {
  return h && h->header->magic_value == magic && h->header->version == 1 &&
    h->header->pid == h->pid && h->header->start == h->start;
}
}

extern "C" void* onset_heartbeat_open(const char* path, int writer,
                                      std::uint64_t pid, std::uint64_t start) {
  if (!path || (writer != 0 && writer != 1) || !pid || !start ||
      (writer && pid != static_cast<std::uint64_t>(getpid()))) {
    errno = EINVAL; return nullptr;
  }
  const int fd = open(path, O_CLOEXEC | O_NOFOLLOW |
                     (writer ? O_RDWR | O_CREAT | O_EXCL : O_RDONLY), 0600);
  if (fd < 0) return nullptr;
  void* memory = MAP_FAILED;
  Handle* handle = nullptr;
  struct stat st{};
  bool okay = !writer || ftruncate(fd, bytes) == 0;
  okay = okay && fstat(fd, &st) == 0 && S_ISREG(st.st_mode) &&
    st.st_uid == getuid() && st.st_nlink == 1 &&
    (st.st_mode & 0777) == 0600 && st.st_size == static_cast<off_t>(bytes);
  if (okay) memory = mmap(nullptr, bytes, writer ? PROT_READ | PROT_WRITE : PROT_READ,
                          MAP_SHARED, fd, 0);
  if (memory != MAP_FAILED) {
    auto* header = static_cast<Header*>(memory);
    if (writer) new (header) Header{magic, 1, pid, start, {0}};
    handle = new (std::nothrow) Handle{header, pid, start, writer != 0};
    if (handle && !valid(handle)) { delete handle; handle = nullptr; }
  }
  close(fd);
  if (!handle) {
    if (memory != MAP_FAILED) munmap(memory, bytes);
    if (writer) unlink(path);
    errno = EINVAL;
  }
  return handle;
}

extern "C" int onset_heartbeat_read(void* pointer, std::uint64_t* stamp) {
  auto* h = static_cast<Handle*>(pointer);
  if (!valid(h) || !stamp) return -1;
  *stamp = h->header->checked_ns.load(std::memory_order_acquire);
  return 0;
}

extern "C" int onset_heartbeat_write(void* pointer, std::uint64_t stamp) {
  auto* h = static_cast<Handle*>(pointer);
  if (!valid(h) || !h->writer || h->pid != static_cast<std::uint64_t>(getpid()) ||
      !stamp || stamp <= h->header->checked_ns.load(std::memory_order_relaxed)) return -1;
  h->header->checked_ns.store(stamp, std::memory_order_release);
  return 0;
}

extern "C" void onset_heartbeat_close(void* pointer) {
  auto* h = static_cast<Handle*>(pointer);
  if (!h) return;
  if (valid(h) && h->writer && h->pid == static_cast<std::uint64_t>(getpid()))
    h->header->checked_ns.store(0, std::memory_order_release);
  munmap(h->header, bytes);
  delete h;
}
