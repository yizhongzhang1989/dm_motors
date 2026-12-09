#pragma once
// Simulation-only margin detector. Original full-history rules plus a15.8ms inner interval.
// Both pair endpoints remain inside prezero20ms throughout a0..4ms withdrawal delay.
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <stdexcept>

namespace contact_motion_margin {
constexpr double position_bin = 25. / 65535.;
struct Observation {
  int axis;
  uint64_t sequence;
  double receive, arrival, position;
  bool valid, active;
};
struct AxisWitness {
  size_t samples;
  double delta_mrad, last_age_ms;
  uint64_t last_count;
  double latest_host_time;
};
struct Event {
  double host_time, relative_time, clearance_mrad;
  std::array<AxisWitness, 3> axes;
};
class Detector {
 public:
  Detector(double go, bool lower) : go_(go), sign_(lower ? 1 : -1),
    boundary_(lower ? -334.6786850441074 : -328.99126610741183) {
    if (!std::isfinite(go) || go < 0) throw std::invalid_argument("Invalid GO");
  }
  const std::optional<Event> & observe(const Observation & o) {
    if (o.axis < 1 || o.axis > 3 || !o.sequence || !std::isfinite(o.receive) ||
      !std::isfinite(o.arrival) || !std::isfinite(o.position) || o.receive < 0 ||
      o.arrival < o.receive || (now_ && o.arrival < *now_))
      throw std::invalid_argument("Invalid observation or regressed arrival");
    const auto i = size_t(o.axis - 1);
    const auto & previous = last_[i];
    if (previous && (o.sequence <= previous->sequence || o.receive < previous->receive))
      throw std::invalid_argument("Repeated/reordered feedback");
    if (previous && (o.sequence != previous->sequence + 1 || o.receive <= previous->receive ||
      o.receive - previous->receive >= .020)) histories_[i].clear();
    now_ = o.arrival; last_[i] = o; histories_[i].push_back(o);
    if (histories_[i].size() > 64) histories_[i].pop_front();
    for (auto & h : histories_)
      while (!h.empty() && h.front().receive < *now_ - .020) h.pop_front();
    if (o.axis == 2 && o.receive >= go_ && o.valid && o.active &&
      sign_ * (o.position - boundary_) <= 2 * position_bin) near_face_ = true;
    if (event_) return event_;
    if (*now_ >= go_ + 25.9) {expired_ = true; return event_;}
    if (expired_ || *now_ < go_ + 8 || !near_face_) return event_;
    Event candidate{*now_, *now_ - go_, 0., {}};
    for (size_t a = 0; a < 3; ++a) {
      const auto & h = histories_[a];
      if (h.size() < 5 || *now_ - h.front().receive < .015 ||
        *now_ - h.back().receive >= .020) return event_;
      for (const auto & p : h) if (!p.valid || !p.active) return event_;
      const double delta = h.back().position - h.front().position;
      if ((a == 2 ? -sign_ : sign_) * delta < position_bin - 1e-8) return event_;
      const Observation * first = nullptr, * last = nullptr;
      size_t inside = 0;
      for (const auto & packet : h) {
        if (*now_ - .0159 <= packet.receive && packet.receive <= *now_ - .0001) {
          if (!first) first = &packet;
          last = &packet; ++inside;
        }
      }
      if (inside < 5 || (a == 2 ? -sign_ : sign_) * (last->position-first->position) < position_bin-1e-8)
        return event_;
      candidate.axes[a] = {h.size(), delta * 1000, (*now_ - h.back().receive) * 1000,
        h.back().sequence, h.back().arrival};
    }
    const double clearance = sign_ * (histories_[1].back().position - boundary_);
    if (clearance < 2 * position_bin) return event_;
    candidate.clearance_mrad = clearance * 1000;
    event_ = candidate;
    return event_;
  }
 private:
  double go_, sign_, boundary_;
  std::array<std::deque<Observation>, 3> histories_;
  std::array<std::optional<Observation>, 3> last_;
  std::optional<double> now_;
  std::optional<Event> event_;
  bool near_face_{false}, expired_{false};
};
}  // namespace contact_motion_margin_margin
