#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <optional>
#include <stdexcept>
#include <string>

namespace surface_research {
struct Native80Wire {
  std::uint32_t can_id{};
  std::array<std::uint8_t,8> data{};
  std::uint8_t length{8};
};
struct Native80Binding {
  std::uint8_t axis{};
  std::string source;
  std::uint64_t epoch{}, bus_epoch{}, lifecycle{};
};
struct Native80Request {
  Native80Binding binding;
  std::uint64_t sequence{};
  std::int64_t requested_ns{}, tx_ns{};
  Native80Wire wire;
};
struct Native80Observation {
  Native80Request request;
  Native80Wire reply;
  std::int64_t rx_ns{}, completed_ns{};
  std::uint32_t raw_value{};
  double position{};
};
struct Native80Pair {
  std::int64_t common_ns{};
  std::array<double,2> position{};
  std::array<std::int64_t,2> lower_ns{}, upper_ns{};
  std::array<std::uint64_t,2> lower_sequence{}, upper_sequence{};
};

// Offline source boundary, not a production subscription or hardware admission.
// Time means host RX time, not the unknown device acquisition time. Every
// interpolation endpoint must already be received AND delivered to this caller.
class Native80Pairs {
 public:
  static constexpr std::int64_t max_age=20'000'000;
  explicit Native80Pairs(std::array<Native80Binding,2> bindings):binding_(std::move(bindings)) {
    for(std::size_t a=0;a<2;++a) {
      const auto& b=binding_[a];
      if(b.axis!=a+1 || b.source.empty() || !b.epoch || !b.bus_epoch || !b.lifecycle)
        throw std::invalid_argument("Invalid RID80 source binding");
    }
  }
  void request(const Native80Request& r,std::int64_t now) {
    const auto a=axis(r.binding);check_binding(r.binding,a);
    if(retired_ || pending_[a] || r.sequence!=sequence_[a]+1 || r.requested_ns<0 ||
       r.requested_ns>r.tx_ns || r.tx_ns!=now || now<clock_[a] ||
       now-r.requested_ns>max_age || r.wire.can_id!=0x7ff || r.wire.length!=8 ||
       r.wire.data!=std::array<std::uint8_t,8>{r.binding.axis,0,0x33,80,0,0,0,0})
      throw std::invalid_argument("Invalid, duplicate or concurrent RID80 request");
    pending_[a]=r;clock_[a]=now;
  }
  void accept(const Native80Observation& o,std::int64_t now) {
    const auto a=axis(o.request.binding);check_binding(o.request.binding,a);
    if(retired_ || !pending_[a] || !same_request(o.request,*pending_[a]) ||
       o.rx_ns<o.request.tx_ns || o.completed_ns<o.rx_ns || now<o.completed_ns ||
       now<clock_[a] || now-o.request.requested_ns>max_age ||
       o.reply.can_id!=0 || o.reply.length!=8 ||
       o.reply.data[0]!=a+1 || o.reply.data[1]!=0 || o.reply.data[2]!=0x33 || o.reply.data[3]!=80)
      throw std::invalid_argument("Unbound, stale or noncausal RID80 reply");
    std::uint32_t raw=0;
    for(unsigned i=0;i<4;++i)raw|=std::uint32_t(o.reply.data[4+i])<<(8*i);
    float value;std::memcpy(&value,&raw,4);
    if(raw!=o.raw_value || !std::isfinite(value) || o.position!=double(value) ||
       (!history_[a].empty() && (o.rx_ns<=history_[a].back().rx_ns ||
        o.completed_ns<history_[a].back().completed_ns ||
        o.rx_ns-history_[a].back().rx_ns>max_age)))
      throw std::invalid_argument("RID80 raw value, clock or continuity mismatch");
    // Validate before changing counters, history, pending request or origin.
    auto next=history_[a];next.push_back(o);if(next.size()>8)next.pop_front();
    history_[a]=std::move(next);sequence_[a]=o.request.sequence;
    pending_[a].reset();clock_[a]=now;
  }
  std::optional<Native80Pair> pair(std::int64_t now) const {
    if(retired_ || now<0)throw std::invalid_argument("Retired RID80 lifecycle");
    if(history_[0].empty() || history_[1].empty())return std::nullopt;
    Native80Pair p;
    p.common_ns=std::min(history_[0].back().rx_ns,history_[1].back().rx_ns);
    for(std::size_t a=0;a<2;++a) {
      const auto& h=history_[a];
      if(now<clock_[a] || now<h.back().completed_ns || now-p.common_ns>max_age)
        throw std::invalid_argument("Stale or future RID80 pair");
      auto hi=std::lower_bound(h.begin(),h.end(),p.common_ns,
        [](const auto& s,std::int64_t t){return s.rx_ns<t;});
      if(hi==h.end())return std::nullopt;
      auto lo=hi;
      if(hi->rx_ns!=p.common_ns) {
        if(hi==h.begin())return std::nullopt;
        lo=std::prev(hi);
      }
      if(hi->completed_ns>now || lo->completed_ns>now || now-lo->rx_ns>max_age ||
         hi->rx_ns-lo->rx_ns>max_age)
        throw std::invalid_argument("Invalid RID80 interpolation bracket");
      p.position[a]=hi==lo ? lo->position : lo->position+
        double(p.common_ns-lo->rx_ns)/double(hi->rx_ns-lo->rx_ns)*(hi->position-lo->position);
      p.lower_ns[a]=lo->rx_ns;p.upper_ns[a]=hi->rx_ns;
      p.lower_sequence[a]=lo->request.sequence;p.upper_sequence[a]=hi->request.sequence;
    }
    return p;
  }
  // Capture this stream's own paired origin. Never import compact-position or
  // RID81 anchors, nor round absolute positions into an approximate 25 rad turn.
  Native80Pair bind_origin(std::int64_t now) {
    if(origin_)throw std::invalid_argument("RID80 origin already bound");
    auto p=pair(now);if(!p)throw std::invalid_argument("RID80 origin has no causal pair");
    origin_=*p;return *p;
  }
  const std::optional<Native80Pair>& origin() const {return origin_;}
  void retire() {retired_=true;history_={};pending_={};origin_.reset();}
  bool retired() const {return retired_;}
 private:
  static std::size_t axis(const Native80Binding& b) {
    if(b.axis<1 || b.axis>2)throw std::invalid_argument("Wrong RID80 axis");
    return b.axis-1;
  }
  void check_binding(const Native80Binding& b,std::size_t a) const {
    const auto& q=binding_[a];
    if(b.axis!=q.axis || b.source!=q.source || b.epoch!=q.epoch ||
       b.bus_epoch!=q.bus_epoch || b.lifecycle!=q.lifecycle)
      throw std::invalid_argument("RID80 source or epoch changed");
  }
  static bool same_request(const Native80Request& a,const Native80Request& b) {
    return a.sequence==b.sequence && a.requested_ns==b.requested_ns && a.tx_ns==b.tx_ns &&
      a.wire.can_id==b.wire.can_id && a.wire.length==b.wire.length && a.wire.data==b.wire.data;
  }
  std::array<Native80Binding,2> binding_;
  std::array<std::optional<Native80Request>,2> pending_;
  std::array<std::deque<Native80Observation>,2> history_;
  std::array<std::uint64_t,2> sequence_{};
  std::array<std::int64_t,2> clock_{};
  std::optional<Native80Pair> origin_;
  bool retired_{};
};
} // namespace surface_research
