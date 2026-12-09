#pragma once

// Pure causal compact-feedback predicate. No ROS, device action or truth state.
#include <array>
#include <cstdint>
#include <deque>
#include <stdexcept>

namespace ac_moving_coast
{
using Time = int64_t;
constexpr Time ms = 1000000;
constexpr Time first_elapsed = 23400 * ms, last_elapsed = 25446 * ms;
struct Sample {Time acquired, delivered; unsigned position, status;};
enum class Kind {None, Moving, Fallback};
struct Evidence {
  std::array<std::array<int, 2>, 2> directed_bins{};
  std::array<std::array<size_t, 2>, 2> counts{};
  bool fresh = false, moving = false;
};
struct Decision {Kind kind = Kind::None; Time at = -1; Evidence evidence{};};

class Policy
{
public:
  explicit Policy(Time go): go_(go) {if (go < 0) throw std::invalid_argument("Negative start");}
  void observe(unsigned axis, const Sample & s, Time now)
  {
    if ((axis != 1 && axis != 3) || s.acquired < 0 || s.delivered < s.acquired ||
        now < s.delivered || s.position > 65535 || s.status > 1)
      throw std::invalid_argument("Invalid causal compact observation");
    auto & q = history_[axis == 1 ? 0 : 1];
    if (!q.empty() && (s.acquired <= q.back().acquired || s.delivered < q.back().delivered))
      throw std::invalid_argument("Repeated or reordered compact observation");
    q.push_back(s);
    while (!q.empty() && q.front().acquired < now - 120 * ms) q.pop_front();
  }
  Evidence evidence(Time now) const
  {
    Evidence e; e.fresh = true; e.moving = true;
    for (size_t a = 0; a < 2; ++a) {
      const auto & q = history_[a];
      if (q.empty() || q.back().delivered > now || q.back().acquired > now ||
          now - q.back().acquired >= 20 * ms || q.back().status != 1) {
        e.fresh = false; e.moving = false; continue;
      }
      for (size_t w = 0; w < 2; ++w) {
        const Time length = (w == 0 ? 20 : 100) * ms;
        const Sample * first = nullptr, * last = nullptr;
        bool continuous = true;
        for (const auto & s : q) {
          if (s.acquired < now - length || s.acquired > now || s.delivered > now) continue;
          if (s.status != 1 || (last && s.acquired - last->acquired >= 20 * ms)) continuous = false;
          if (!first) first = &s;
          last = &s; ++e.counts[a][w];
        }
        if (first && last) e.directed_bins[a][w] =
          (a == 0 ? 1 : -1) * (int(last->position) - int(first->position));
        if (!continuous || e.counts[a][w] < 2 || e.directed_bins[a][w] < (w == 0 ? 1 : 4))
          e.moving = false;
      }
    }
    return e;
  }
  Decision decide(Time now, bool healthy)
  {
    if (now < last_decision_) throw std::invalid_argument("Decision clock went backwards");
    last_decision_ = now;
    if (decision_.kind != Kind::None) return decision_;
    if (!healthy || now < go_ + first_elapsed) return {};
    auto e = evidence(now);
    if (!e.fresh) return {}; // Caller must execute its existing fault stop.
    if (now > go_ + last_elapsed) throw std::invalid_argument("Missed latest decision");
    if (e.moving || now == go_ + last_elapsed)
      decision_ = {e.moving ? Kind::Moving : Kind::Fallback, now, e};
    return decision_;
  }
private:
  Time go_, last_decision_ = -1;
  std::array<std::deque<Sample>, 2> history_{};
  Decision decision_{};
};
} // namespace ac_moving_coast
