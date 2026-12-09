#pragma once
#include "signed_static_loading_guard.hpp"
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace surface_research {
// Offline command-generation kernel, not a phase-evidence verifier or a
// hardware source. Event receipts must first be verified independently by the
// caller. All actual A/B/C guards and final prepublication checks remain external.
// A rejected proposal requires termination, never an automatic retry.
class EventInputReference {
 public:
  enum class Phase { Seek=0, Hold=1, Withdraw=2 };
  static constexpr double bin=25./65535., pi=3.14159265358979323846;
  static constexpr double upper=-328.99126610741183, lower=-334.6834718193886;
  static constexpr double withdrawal_speed=.350/10.5;
  struct Binding {
    std::uint64_t go_ns{},epoch{};
    int anchor{};
    double clearance{},origin_a{},origin_b{};
  };
  struct Input {
    int index{};
    std::uint64_t now_ns{},frame_ns{},epoch{},event_sequence{};
    Phase phase{Phase::Seek};
    std::array<unsigned char,8> raw{};
  };
  struct Proposal {
    std::uint64_t revision{},event_sequence{};
    int index{},code{},transition_index{};
    Phase phase{};
    double displacement{},frozen{},position{},kp{},kd{},bound{},age{};
  };

  explicit EventInputReference(Binding b):b_(b) {
    if(!b.go_ns || !b.epoch || b.anchor<0 || b.anchor>=65535 ||
       !std::isfinite(b.clearance) || b.clearance<.15 || b.clearance>.358 ||
       !std::isfinite(b.origin_a) || !std::isfinite(b.origin_b) ||
       std::abs(upper-b.origin_b-b.clearance)>1e-9)
      fail("Invalid immutable reference binding");
    const double c=(b.anchor+.5)*bin-12.5;
    if(b.origin_a-.4 < -12.5+bin || b.origin_a+.4 > 12.5-bin ||
       c-.4 < -12.5+bin || c+.4 > 12.5-bin)
      fail("Original native headroom unavailable");
  }

  static long even_round(double x) {
    const double lo=std::floor(x),f=x-lo;
    return static_cast<long>(f<.5?lo:f>.5?lo+1:
      (static_cast<long>(lo)%2==0?lo:lo+1));
  }
  static double ramp(double x) {return .5*(x-std::sin(pi*x)/pi);}

  Proposal preview(const Input& in) const {
    if(terminal_ || in.index<0 || in.index>=13000 ||
       (!committed_ && in.index!=0) ||
       (committed_ && (in.index<=last_.index || in.index-last_.index>3)) ||
       in.epoch!=b_.epoch || in.raw[0]!=0x13 || std::max(in.raw[6],in.raw[7])>=48 ||
       in.now_ns<b_.go_ns+std::uint64_t(in.index)*2000000ULL ||
       in.now_ns>=b_.go_ns+26000000000ULL ||
       in.now_ns-(b_.go_ns+std::uint64_t(in.index)*2000000ULL)>=6000000ULL ||
       in.frame_ns>in.now_ns || in.now_ns-in.frame_ns>=6000000ULL ||
       (committed_ && (in.now_ns<=last_.now_ns || in.frame_ns<last_.frame_ns ||
          (in.frame_ns==last_.frame_ns && in.raw!=last_.raw))))
      fail("Reference phase, raw identity, chronology or freshness boundary");
    Proposal p{};
    p.index=in.index;p.phase=in.phase;p.event_sequence=in.event_sequence;
    p.revision=revision_;p.transition_index=transition_index_;p.frozen=frozen_;
    const Phase old=committed_?last_.phase:Phase::Seek;
    const std::uint64_t seq=committed_?last_.event_sequence:0;
    if(old==Phase::Hold && in.index-transition_index_>=2760)
      fail("Held event deadline expired before transition");
    if(in.phase==old) {
      if(in.event_sequence!=seq)fail("Unexpected event sequence without transition");
    } else {
      if(!committed_ || in.event_sequence!=seq+1 ||
         !((old==Phase::Seek && in.phase==Phase::Hold) ||
           (old==Phase::Hold && in.phase==Phase::Withdraw)))
        fail("Invalid event transition");
      if(old==Phase::Hold && in.index-transition_index_<2750)
        fail("Held evidence cannot exist before settle plus three seconds");
      p.transition_index=in.index;
      p.frozen=displacement_;
    }
    const double t=in.index/500.;
    if(in.phase==Phase::Seek) {
      if(t>=10.)fail("No contact before fixed acquisition deadline");
      const double excursion=b_.clearance+.040,speed=excursion/7.;
      p.displacement=t<=1?0:t<2?-speed*ramp(t-1):t<=8?-speed*(t-1.5):
        t<9?-speed*(6.5+(t-8)-ramp(t-8)):-excursion;
    } else if(in.phase==Phase::Hold) {
      if(t>=10. && old==Phase::Seek)fail("Late contact event");
      if(in.index-p.transition_index>=2760)fail("Held evidence missing or late");
      p.displacement=p.frozen;
    } else if(in.phase==Phase::Withdraw) {
      const double elapsed=(in.index-p.transition_index)/500.;
      p.displacement=p.frozen+withdrawal_speed*(elapsed<1?ramp(elapsed):elapsed-.5);
    } else fail("Unknown phase");
    p.code=b_.anchor+static_cast<int>(even_round(p.displacement/bin));
    if(p.code<0 || p.code>=65535)fail("Encoded position outside native range");
    const double encoded_delta=(p.code-b_.anchor)*bin;
    const double projected_b=b_.origin_b-encoded_delta;
    // Retain the former prospective B projection. This kernel does NOT gain
    // extra master travel by assuming the measured transmission loss persists.
    if(std::abs(encoded_delta)+2*bin>=.4 ||
       projected_b-bin<lower+.15 || projected_b+bin>upper+.05)
      fail("Original prospective travel or B penetration boundary");
    p.position=(p.code+.5)*bin-12.5;p.kp=82.5*500/4095.;p.kd=1638.5*5/4095.;
    const double measured_p=((unsigned(in.raw[1])<<8)|in.raw[2])*bin-12.5;
    const double measured_v=((unsigned(in.raw[3])<<4)|(in.raw[4]>>4))*100./4095.-50.;
    p.age=(in.now_ns-in.frame_ns)*1e-9;
    // Reserve the entire remaining original6ms validity interval. Actual
    // source publication must still recheck the same frame at publication.
    p.bound=admit_static_loading(p.position,0.,p.kp,p.kd,0.,measured_p,measured_v,
                                 std::nextafter(.006,0.));
    return p;
  }

  void commit(const Input& in,const Proposal& p) {
    const auto x=preview(in);
    if(p.revision!=x.revision || p.event_sequence!=x.event_sequence ||
       p.index!=x.index || p.code!=x.code || p.transition_index!=x.transition_index ||
       p.phase!=x.phase || p.displacement!=x.displacement || p.frozen!=x.frozen ||
       p.position!=x.position || p.kp!=x.kp || p.kd!=x.kd || p.bound!=x.bound || p.age!=x.age)
      fail("Altered or stale reference proposal");
    last_=in;displacement_=p.displacement;frozen_=p.frozen;
    transition_index_=p.transition_index;committed_=true;++revision_;
  }
  void terminate() {terminal_=true;}
  std::uint64_t revision() const {return revision_;}

 private:
  [[noreturn]] static void fail(const char* message) {throw std::invalid_argument(message);}
  Binding b_;Input last_{};
  std::uint64_t revision_{};
  int transition_index_{};
  double displacement_{},frozen_{};
  bool committed_{false},terminal_{false};
};
} // namespace surface_research
