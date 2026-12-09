#pragma once
// External C fixture preparation only. No motor or ROS operations.
#include "bounded_unloaded_return.hpp"
#include <cstdint>
#include <deque>
#include <limits>

namespace surface_research::feedback_pose {
constexpr double bin=25./65535.;
constexpr double seek_limit=6., active_limit=7., rate_limit=.02, reference_limit=.05;
inline void require(bool ok,const char* message) { if(!ok)throw std::runtime_error(message); }
inline double native(unsigned code) { require(code<=65535,"pose native code");return code*bin-12.5; }
inline double center(int code) { require(code>=0&&code<65535,"pose request code");return -12.5+(code+.5)*bin; }
inline int nearest(double p) {
  require(std::isfinite(p)&&p>=-12.5&&p<=12.5,"pose finite reference");
  const int code=int(std::round((p+12.5)/bin-.5));
  require(code>=0&&code<65535,"pose interior reference");return code;
}
inline double gain(int code,double maximum) { return (code+.5)*maximum/4095.; }
struct Sample {
  uint64_t ns{};unsigned code{},status{},mos{},rotor{};double velocity{};
  double time() const {return ns*1e-9;}
  double position() const {return native(code);}
};
class History {
 public:
  explicit History(bool disabled=false):disabled_(disabled){}
  void observe(const Sample& s) {
    require(s.ns&&s.code<=65535&&s.status<=1&&s.mos<48&&s.rotor<48&&
      std::isfinite(s.velocity)&&std::abs(s.velocity)<=.5,"pose feedback boundary");
    require(!disabled_||s.status==0,"pose A must remain disabled");
    require(rows_.empty()||s.ns>rows_.back().ns,"pose feedback order");
    rows_.push_back(s);++count_;
    while(rows_.size()>2&&rows_[1].time()<s.time()-.6)rows_.pop_front();
    require(rows_.size()<=1024,"pose feedback buffer capacity");
  }
  const Sample& latest(double now,unsigned status) const {
    require(!rows_.empty(),"pose missing feedback");const auto& s=rows_.back();
    require(std::isfinite(now)&&now>=s.time()&&now-s.time()<.006,"pose stale or future feedback");
    require(s.status==status,"pose feedback lifecycle");return s;
  }
  bool settled(double now,double go,double origin,unsigned status) const {
    const double begin=now-.5;
    if(begin<go||rows_.empty()||rows_.front().time()>begin)return false;
    size_t first=0;
    while(first+1<rows_.size()&&rows_[first+1].time()<=begin)++first;
    unsigned lo=65535,hi=0;
    for(size_t i=first;i<rows_.size();++i) {
      const auto& s=rows_[i];
      if(s.status!=status)return false;
      if(std::abs(s.position()-origin)>2*bin+1e-12)return false;
      if(i>first&&s.time()-rows_[i-1].time()>=.006)return false;
      lo=std::min(lo,s.code);hi=std::max(hi,s.code);
    }
    return hi-lo<=2;
  }
  uint64_t count() const {return count_;}
 private:
  std::deque<Sample> rows_;uint64_t count_{};bool disabled_{};
};
struct Observation {History a{true},c;};
enum class Phase {Seek,Unload,Done};
struct State {
  double time{},reference{},residual{},unload_start{-1};Phase phase{Phase::Seek};uint64_t revision{};
};
struct Proposal {
  State next;uint64_t previous_revision{};double time{},position{},kp{},kd{},bound{},declared{};
  int p_code{},d_code{},position_code{};bool limited{},done{};
};
class Controller {
 public:
  Controller(double go,double original_a,double original_c,const Observation& observations,double armed_reference,double initialization_time=-1)
    :go_(go),a_(original_a),c_(original_c) {
    for(double v:{go,a_,c_,armed_reference})require(std::isfinite(v),"pose finite initialization");
    require(go>0&&std::abs(a_)<=12.5&&std::abs(c_)<=12.5,"pose original reference bounds");
    const double now=initialization_time<0?go:initialization_time;
    require(std::isfinite(now)&&now>=go&&now<=go+.004,"pose initialization time");
    initial_a_=observations.a.latest(now,0).position();initial_c_=observations.c.latest(now,1).position();
    require(std::abs(initial_a_-a_)<=.02&&std::abs(initial_c_-c_)<=.02,"pose entry displacement");
    require(std::abs(armed_reference-center(nearest(armed_reference)))<1e-10&&
      std::abs(armed_reference-initial_c_)<=2*bin,"pose armed reference changed");
    state_.time=now;state_.reference=armed_reference;
  }
  Proposal propose(double now,const Observation& observations) const {
    require(state_.phase!=Phase::Done,"pose completed state cannot restart");
    require(std::isfinite(now)&&now>=state_.time&&now-state_.time<.008&&
      (!state_.revision||now>state_.time),"pose control time boundary");
    const auto& a=observations.a.latest(now,0);const auto& c=observations.c.latest(now,1);
    require(std::abs(a.position()-initial_a_)<=.02&&std::abs(c.position()-initial_c_)<=.02,"pose actual travel");
    Proposal p;p.next=state_;p.previous_revision=state_.revision;p.time=now;
    p.next.time=now;p.next.revision=state_.revision+1;
    if(state_.phase==Phase::Seek) {
      if(observations.a.settled(now,go_,a_,0)&&observations.c.settled(now,go_,c_,1)) {
        require(now<go_+seek_limit,"pose arrival after seek deadline");
        p.next.phase=Phase::Unload;p.next.unload_start=now;p.next.residual=0;
      } else require(now<go_+seek_limit,"pose seek deadline");
    }
    if(p.next.phase==Phase::Unload) {
      const double elapsed=now-p.next.unload_start;
      if(now>=p.next.unload_start+1.) {
        require(now<=p.next.unload_start+1.004&&now<=go_+active_limit+.004,"pose withdrawal deadline");
        p.done=true;p.next.phase=Phase::Done;return p;
      }
      const double u=std::clamp(elapsed,0.,1.);const double smooth=u*u*u*(10.+u*(-15.+6.*u));
      p.p_code=int(std::floor(82*(1-smooth)+.5));p.d_code=int(std::floor(2457*(1-smooth)+.5));
      p.position_code=nearest(state_.reference);p.position=center(p.position_code);p.declared=p.position;
      p.kp=gain(p.p_code,500);p.kd=gain(p.d_code,5);
      p.bound=surface_research::static_loading_bound(p.position,0,p.kp,p.kd,0,c.position(),c.velocity,now-c.time());
      require(p.bound<=.65,"pose unload working guard");
    } else {
      const double error=c_-c.position();
      const double rate=std::abs(error)<=bin?0:std::clamp(2*error,-rate_limit,rate_limit);
      const int lo=int(std::ceil((c_-reference_limit+12.5)/bin-.5));
      const int hi=int(std::floor((c_+reference_limit+12.5)/bin-.5));
      const double continuous=std::clamp(state_.reference+state_.residual+rate*(now-state_.time),center(lo),center(hi));
      p.declared=center(nearest(continuous));p.p_code=82;p.d_code=2457;
      p.kp=gain(82,500);p.kd=gain(2457,5);
      const auto governed=bounded_unloaded_return::govern(p.declared,c.position(),c.velocity,now-c.time(),p.kp);
      p.position=governed.position;p.position_code=governed.code;p.bound=governed.bound;p.limited=governed.limited;
      require(std::abs(p.position-state_.reference)<=rate_limit*(now-state_.time)+bin+1e-12,"pose quantized reference rate");
      // Retain only sub-code rounding residue. Projection cancels it, so no
      // untransmitted effort bias accumulates while the request is limited.
      p.next.residual=p.limited?0:continuous-p.position;
      require(std::abs(p.next.residual)<=.5*bin+1e-12,"pose quantization residual");
    }
    p.next.reference=p.position;
    return p;
  }
  void commit(const Proposal& p) {
    require(p.previous_revision==state_.revision&&p.next.revision==state_.revision+1,"pose stale proposal commit");
    state_=p.next;
  }
  const State& state() const {return state_;}
  double deadline() const {return state_.phase==Phase::Seek?go_+seek_limit:state_.unload_start+1.;}
 private:
  double go_,a_,c_,initial_a_{},initial_c_{};State state_;
};
} // namespace surface_research::feedback_pose
