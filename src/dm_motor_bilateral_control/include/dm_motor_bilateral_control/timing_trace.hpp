#pragma once

#include <array>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace dm_motor_bilateral_control
{
// Optional experiment instrumentation. Recording never allocates or writes to
// disk; an exhausted buffer only drops trace records, never motor commands.
// One single-threaded executor owns this buffer. Flush after the explicit STOP.
class TimingTrace
{
public:
  struct Record
  {
    int kind{0};  // 1/2: accepted A/B feedback callback; 3: target dispatch.
    unsigned phase{0};
    double host_time{0}, control_time{0}, common_time{-1};
    std::array<double, 2> feedback_time{};
    std::array<uint64_t, 2> feedback_sequence{}, target_sequence{};
    uint64_t command_count{0};
  };

  TimingTrace(const std::string & path, size_t capacity)
  : file_(nullptr, &std::fclose), capacity_(capacity)
  {
    if (path.empty() || capacity == 0 || capacity > 2000000) {
      throw std::invalid_argument("Timing trace needs a new path and capacity in [1,2000000]");
    }
    file_.reset(std::fopen(path.c_str(), "wx"));
    if (!file_) {throw std::runtime_error("Cannot create timing trace: " + std::string(std::strerror(errno)));}
    records_.resize(capacity);  // Allocate and touch the storage before enabling.
    records_.clear();
  }

  ~TimingTrace() {flush();}

  void record(const Record & value) noexcept
  {
    if (!file_ || records_.size() == capacity_) {++dropped_; return;}
    records_.push_back(value);  // Trivial value, within preallocated storage.
  }

  bool flush() noexcept
  {
    if (!file_) {return saved_;}
    auto * stream = file_.get();
    bool ok = std::fprintf(stream,
      "kind,phase,host_time,control_time,common_time,feedback_time_a,feedback_time_b,"
      "feedback_sequence_a,feedback_sequence_b,target_sequence_a,target_sequence_b,command_count\n") >= 0;
    for (const auto & r : records_) {
      if (std::fprintf(stream, "%d,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%llu,%llu,%llu,%llu,%llu\n",
          r.kind, r.phase, r.host_time, r.control_time, r.common_time,
          r.feedback_time[0], r.feedback_time[1],
          static_cast<unsigned long long>(r.feedback_sequence[0]),
          static_cast<unsigned long long>(r.feedback_sequence[1]),
          static_cast<unsigned long long>(r.target_sequence[0]),
          static_cast<unsigned long long>(r.target_sequence[1]),
          static_cast<unsigned long long>(r.command_count)) < 0) {ok = false; break;}
    }
    ok = std::fprintf(stream, "# rows=%zu dropped=%llu capacity=%zu clock=steady_seconds\n",
      records_.size(), static_cast<unsigned long long>(dropped_), capacity_) >= 0 && ok;
    ok = std::fclose(file_.release()) == 0 && ok;
    saved_ = ok;
    return saved_;
  }

  size_t size() const {return records_.size();}
  uint64_t dropped() const {return dropped_;}

private:
  std::unique_ptr<std::FILE, decltype(&std::fclose)> file_;
  std::vector<Record> records_;
  size_t capacity_;
  uint64_t dropped_{0};
  bool saved_{false};
};
}  // namespace dm_motor_bilateral_control
