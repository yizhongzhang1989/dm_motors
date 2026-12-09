#pragma once

#include <cmath>
#include <stdexcept>
#include <string>

// A constant native damping source. A_OFF reports an already observed hardware
// disable; it never requests or proves disable. Two independent supervisors
// must bind that report to actual raw/typed A feedback after C-off + 5 seconds.
namespace a_damping_stream {
enum class Kind { None, Probe, Check, Arm, Start, Release, Abort, Failure };
struct Event {
  Kind kind{Kind::None};
  std::string reason;
  double trigger_time{};
};
constexpr double duration = 31.5;
constexpr double minimum_off_elapsed = 31.;
constexpr double off_notice_age = .020;

class Gate {
 public:
  Event feed(const std::string &data, bool ready, double now) {
    if (!clock(now)) return fail("invalid_input_clock_or_terminal");
    buffer_ += data;
    if (buffer_.size() > 128) return fail("stdin_overflow");
    Event result;
    size_t newline;
    while ((newline = buffer_.find('\n')) != std::string::npos) {
      const auto line = buffer_.substr(0, newline);
      buffer_.erase(0, newline + 1);
      if (line == "ABORT") return abort();
      if (result.kind != Kind::None) return fail("multiple_commands");
      if (line == "PROBE" && ready && !armed_ && !probed_) {
        probed_ = true;
        result.kind = Kind::Probe;
      } else if (line == "CHECK" && ready && probed_ && !armed_ && !checked_) {
        checked_ = true;
        result.kind = Kind::Check;
      } else if (line == "ARM" && ready && checked_ && !armed_) {
        armed_ = true;
        result.kind = Kind::Arm;
      } else if (line == "GO" && ready && armed_ && !started_) {
        started_ = true;
        result.kind = Kind::Start;
      } else if (line.rfind("A_OFF ", 0) == 0 && ready && start_bound_) {
        double stamp;
        size_t used;
        const auto token = line.substr(6);
        // Avoid permissive whitespace/hex parsing in std::stod.
        if (token.empty() || token.find_first_not_of("0123456789.eE+-") != std::string::npos)
          return fail("invalid_off_clock");
        try { stamp = std::stod(token, &used); }
        catch (const std::exception &) { return fail("invalid_off_clock"); }
        if (used != token.size() || !std::isfinite(stamp) ||
            stamp < start_ + minimum_off_elapsed || stamp > now ||
            now - stamp > off_notice_age || now >= start_ + duration)
          return fail("invalid_off_clock");
        if (!buffer_.empty()) return fail("extra_input_after_off_notice");
        terminal_ = true;
        return {Kind::Release, "A_disabled_feedback_notice", stamp};
      } else return fail("invalid_command");
    }
    if (!buffer_.empty()) {
      const bool prefix = std::string("ABORT").rfind(buffer_, 0) == 0 ||
        (!armed_ && !probed_ && std::string("PROBE").rfind(buffer_, 0) == 0) ||
        (!armed_ && probed_ && !checked_ && std::string("CHECK").rfind(buffer_, 0) == 0) ||
        (!armed_ && checked_ && std::string("ARM").rfind(buffer_, 0) == 0) ||
        (armed_ && !started_ && std::string("GO").rfind(buffer_, 0) == 0) ||
        (start_bound_ && (std::string("A_OFF ").rfind(buffer_, 0) == 0 ||
                         buffer_.rfind("A_OFF ", 0) == 0));
      if (!prefix) return fail("invalid_stdin");
    }
    return result;
  }

  void bind_start(double started) {
    if (terminal_ || !started_ || start_bound_ || !std::isfinite(started) ||
        started < last_clock_) throw std::invalid_argument("Invalid producer START binding");
    start_ = last_clock_ = started;
    start_bound_ = true;
  }

  Event tick(double now) {
    if (!clock(now)) return fail("invalid_tick_clock_or_terminal");
    if (started_ && !start_bound_) return fail("missing_start_binding");
    if (start_bound_ && now >= start_ + duration) return fail("A_off_notice_timeout");
    return {};
  }
  Event eof() { return fail("stdin_eof"); }

 private:
  bool clock(double now) {
    if (terminal_ || !std::isfinite(now) || now < 0 ||
        (clock_seen_ && now < last_clock_)) return false;
    clock_seen_ = true;
    last_clock_ = now;
    return true;
  }
  Event fail(const std::string &reason) {
    terminal_ = true;
    return {Kind::Failure, reason, 0};
  }
  Event abort() { terminal_ = true; return {Kind::Abort, "stdin_abort", 0}; }
  bool probed_{}, checked_{}, armed_{}, started_{}, start_bound_{}, terminal_{}, clock_seen_{};
  double start_{}, last_clock_{};
  std::string buffer_;
};
}  // namespace a_damping_stream
