#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <istream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace rig_plan {

struct Target {
  double position{}, velocity{}, kp{}, kd{}, torque{};
};

struct Knot {
  double time{};
  Target target;
};

struct Plan {
  std::map<int, std::vector<Knot>> axes;
  double duration{};

  // The final knot declares the common end time. At that time every field is
  // neutral; endpoint values are never sent as an additional motion command.
  Target sample(int axis, double elapsed) const {
    if (!std::isfinite(elapsed) || elapsed < 0) {
      throw std::runtime_error("Invalid sample time");
    }
    const auto &knots = axes.at(axis);
    if (elapsed >= duration) return {};
    auto upper = std::upper_bound(knots.begin(), knots.end(), elapsed,
      [](double time, const Knot &knot) { return time < knot.time; });
    return std::prev(upper)->target;
  }
};

inline double number(const std::string &text) {
  size_t end = 0;
  double result;
  try { result = std::stod(text, &end); }
  catch (const std::exception &) { throw std::runtime_error("Invalid number: " + text); }
  if (end != text.size() || !std::isfinite(result)) {
    throw std::runtime_error("Non-finite or malformed number: " + text);
  }
  return result;
}

inline Plan parse(std::istream &input) {
  Plan plan;
  std::string line;
  size_t line_number = 1;
  if (!std::getline(input, line)) throw std::runtime_error("Empty plan");
  if (!line.empty() && line.back() == '\r') line.pop_back();
  if (line != "time,axis,position,velocity,kp,kd,torque") {
    throw std::runtime_error("Expected CSV header time,axis,position,velocity,kp,kd,torque");
  }
  while (std::getline(input, line)) {
    ++line_number;
    if (!line.empty() && line.back() == '\r') line.pop_back();
    try {
      std::array<std::string, 7> cells;
      size_t begin = 0;
      for (size_t column = 0; column < cells.size(); ++column) {
        const auto comma = line.find(',', begin);
        if ((column + 1 == cells.size()) != (comma == std::string::npos)) {
          throw std::runtime_error("Expected exactly seven CSV fields");
        }
        cells[column] = line.substr(begin, comma == std::string::npos ? comma : comma - begin);
        begin = comma == std::string::npos ? line.size() : comma + 1;
      }
      if (cells[1] != "1" && cells[1] != "2" && cells[1] != "3") {
        throw std::runtime_error("Axis must be 1, 2 or 3");
      }
      Knot knot{number(cells[0]), {number(cells[2]), number(cells[3]),
        number(cells[4]), number(cells[5]), number(cells[6])}};
      if (knot.time < 0 || knot.target.kp < 0 || knot.target.kp > 500 ||
          knot.target.kd < 0 || knot.target.kd > 5) {
        throw std::runtime_error("Time must be nonnegative; MIT kp must be 0..500 and kd 0..5");
      }
      auto &knots = plan.axes[std::stoi(cells[1])];
      if (knots.empty() ? knot.time != 0 : knot.time <= knots.back().time) {
        throw std::runtime_error("Each axis must start at zero and have strictly increasing times");
      }
      if (knots.empty() && (knot.target.velocity != 0 || knot.target.torque != 0)) {
        throw std::runtime_error("Each initial target must have zero velocity and torque for ARM");
      }
      knots.push_back(knot);
    } catch (const std::exception &error) {
      throw std::runtime_error("Plan line " + std::to_string(line_number) + ": " + error.what());
    }
  }
  if (input.bad()) throw std::runtime_error("Cannot read plan");
  if (plan.axes.empty()) throw std::runtime_error("Plan has no axes");
  for (const auto &[axis, knots] : plan.axes) {
    (void)axis;
    if (knots.size() < 2 || knots.back().time <= 0) {
      throw std::runtime_error("Each axis needs a zero-time start and a positive end time");
    }
    if (plan.duration == 0) plan.duration = knots.back().time;
    else if (plan.duration != knots.back().time) {
      throw std::runtime_error("All axes must end at exactly the same duration");
    }
  }
  return plan;
}

enum class InputKind { None, Arm, Start, Abort, Failure };
struct InputEvent {
  InputKind kind{InputKind::None};
  std::string reason;
};

// ARM holds the first target; only a subsequent GO starts the planned clock.
// A lost supervisor is always a failure. The runner
// responds to terminal input events by publishing a fresh neutral to every axis.
class InputGate {
 public:
  InputEvent feed(const std::string &data, bool ready) {
    buffer_ += data;
    if (buffer_.size() > 128) return {InputKind::Failure, "stdin_overflow"};
    InputEvent result;
    size_t newline;
    while ((newline = buffer_.find('\n')) != std::string::npos) {
      const auto line = buffer_.substr(0, newline);
      buffer_.erase(0, newline + 1);
      if (line == "ABORT") return {InputKind::Abort, "stdin_abort"};
      if (result.kind != InputKind::None) return {InputKind::Failure, "multiple_start_commands"};
      if (line == "ARM" && ready && !armed_) {
        armed_ = true;
        result = {InputKind::Arm, {}};
      } else if (line == "GO" && ready && armed_ && !started_) {
        started_ = true;
        result = {InputKind::Start, {}};
      } else return {InputKind::Failure, "invalid_start_command"};
    }
    if (!buffer_.empty() && std::string("ABORT").find(buffer_) != 0 &&
        ((armed_ || std::string("ARM").find(buffer_) != 0) &&
         (!armed_ || started_ || std::string("GO").find(buffer_) != 0))) {
      return {InputKind::Failure, "invalid_stdin"};
    }
    return result;
  }
  InputEvent eof() const { return {InputKind::Failure, "stdin_eof"}; }

 private:
  bool armed_{false};
  bool started_{false};
  std::string buffer_;
};

}  // namespace rig_plan
