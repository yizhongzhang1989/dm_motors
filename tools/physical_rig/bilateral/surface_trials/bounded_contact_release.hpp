#pragma once
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace surface_research {
class BoundedContactRelease {
 public:
  static constexpr double threshold=.5;
  static constexpr std::int64_t maximum_receive_age=64; // 2 ms at selected32kHz.
  enum class Source {Received=1,Preview=2};
  struct Event {std::int64_t tick=-1,receive_tick=-1;Source source=Source::Received;double estimate{};};

  bool observe(std::int64_t tick,std::int64_t receive_tick,double estimate,Source source) {
    if(tick<0 || receive_tick<0 || receive_tick>tick || tick-receive_tick>maximum_receive_age ||
       !std::isfinite(estimate) || (source!=Source::Received && source!=Source::Preview) ||
       (last_tick_>=0 && tick<last_tick_))
      throw std::invalid_argument("Invalid bounded-load received estimate");
    if(event_.tick>=0)return false;
    last_tick_=tick;
    if(std::abs(estimate)<threshold)return false;
    event_={tick,receive_tick,source,estimate};return true;
  }
  const Event& event()const{return event_;}
 private:
  std::int64_t last_tick_=-1;
  Event event_;
};
} // namespace surface_research
