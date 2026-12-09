#pragma once
#include "signed_static_loading_guard.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace surface_research {

// Software research candidate only. No publisher, enable path, or hardware
// admission. The caller must retain the independent bus/state/owner guards,
// final fresh prepublication check, fixed endpoint and source-scoped STOP.
class WithdrawalProgressGovernor {
 public:
  static constexpr double bin=25./65535., speed=.023076923076923075;
  static constexpr int begin_index=7750, end_index=13000;
  struct Input {
    int index{};
    double now{};
    std::uint64_t epoch{},frame_ns{};
    std::array<unsigned char,8> raw{};
  };
  struct Proposal {
    std::uint64_t revision{};
    int index{},position_code{},velocity_code{},p_code{};
    double alpha{},progress{},increment{},nominal_increment{};
    double position{},velocity{},kp{},kd{},bound{},age{},planning_bound{},planning_age{};
  };

  WithdrawalProgressGovernor(int anchor,double clearance,std::uint64_t epoch,double go)
    :anchor_(anchor),clearance_(clearance),go_(go),epoch_(epoch) {
    // Historical entry ranges are accepted only for offline replay. Current
    // hardware admission must separately bind one declared fresh entry range.
    if(anchor<0 || anchor>=65535 || !std::isfinite(clearance) || clearance<0 ||
       clearance>.25 || epoch==0 || !std::isfinite(go) || go<0)
      fail("Invalid governor binding");
    (void)code(0.);
    (void)code(nominal(26.));
  }

  static double smooth(double x) {
    x=std::clamp(x,0.,1.);return x*x*x*(10.-15.*x+6.*x*x);
  }
  static double nominal(double t) {
    const double d=std::max(0.,t-15.5);
    const double x=std::clamp(d/.5,0.,1.);
    const double integral=x*x*x*x*(2.5-3.*x+x*x);
    return speed*(d<.5 ? .5*integral : d-.25);
  }
  static long even_round(double x) {
    const double lo=std::floor(x),f=x-lo;
    return static_cast<long>(f<.5 ? lo : f>.5 ? lo+1. :
       (static_cast<long>(lo)%2==0 ? lo : lo+1.));
  }
  static int gain(int index) {
    const double t=index/500.;
    return t<=15.5 ? 139 : t<=17.5 ?
      139-static_cast<int>(even_round(16*smooth((t-15.5)/2.))) : 123;
  }

  Proposal preview(const Input& in) const {
    if(ended_ || in.index<begin_index || in.index>=end_index ||
       in.index<last_index_ || (committed_ && in.index==last_index_) ||
       in.index-last_index_>3 || !std::isfinite(in.now) ||
       in.now<go_+in.index/500. || in.now>=go_+26. ||
       in.now-(go_+in.index/500.)>=.006 ||
       (committed_ && in.now<=last_.now) || in.epoch!=epoch_ ||
       in.raw[0]!=0x13 || std::max(in.raw[6],in.raw[7])>=48)
      fail("Governor phase, clock, identity or thermal boundary");
    if(committed_ && (in.frame_ns<last_.frame_ns ||
        (in.frame_ns==last_.frame_ns && in.raw!=last_.raw)))
      fail("Governor raw feedback chronology or identity changed");
    const double sample=in.frame_ns*1e-9,age=in.now-sample;
    const double q=((unsigned(in.raw[1])<<8)|in.raw[2])*25./65535.-12.5;
    const double w=((unsigned(in.raw[3])<<4)|(in.raw[4]>>4))*100./4095.-50.;
    if(!std::isfinite(age) || age<0 || age>=.006 || std::abs(w)>.5)
      fail("Governor original feedback range/freshness boundary");
    const double dt=(in.index-last_index_)/500.;
    const double available=nominal(in.index/500.)-nominal(last_index_/500.);
    if(available<0 || available>speed*dt+1e-15)
      fail("Governor nominal progress boundary");
    const int pc=gain(in.index);
    const double kp=(pc+.5)*500/4095.,kd=1638.5*5/4095.;
    const auto at=[&](double alpha) {
      Proposal p;
      p.revision=revision_;p.index=in.index;p.alpha=alpha;
      p.progress=progress_+alpha*available;
      p.increment=p.progress-progress_;p.nominal_increment=available;
      p.position_code=code(p.progress);
      p.position=(p.position_code+.5)*bin-12.5;
      p.velocity=dt==0 ? 0. : p.increment/dt;
      p.velocity_code=static_cast<int>((p.velocity+50)*4095/100);
      p.p_code=pc;p.kp=kp;p.kd=kd;p.age=age;
      p.bound=static_loading_bound(p.position,p.velocity,kp,kd,0.,q,w,age);
      // Reserve the entire remaining original feedback-validity interval.
      // Optimizing at the current age alone can place a request exactly on
      // .70, leaving no time for computation/publication. No guard is changed.
      p.planning_age=std::nextafter(.006,0.);
      p.planning_bound=static_loading_bound(p.position,p.velocity,kp,kd,0.,q,w,p.planning_age);
      return p;
    };
    const auto full=at(1.);
    if(full.planning_bound<=.70)return full;
    if(available==0)fail("No feasible governor hold target");

    // Position quantization makes a staircase. Enumerate each native-code
    // interval instead of assuming the whole bound is monotone in alpha.
    const int first=at(0.).position_code,last=full.position_code;
    if(last<first || last-first>1)fail("Governor quantized step boundary");
    bool found=false;Proposal best;
    for(int c=first;c<=last;++c) {
      double lo=0.,hi=1.;
      if(c>first) {
        double l=0.,r=1.;
        for(int k=0;k<64;++k){const double m=(l+r)/2.;
          if(at(m).position_code<c)l=m;else r=m;}
        lo=r;
      }
      if(c<last) {
        double l=0.,r=1.;
        for(int k=0;k<64;++k){const double m=(l+r)/2.;
          if(at(m).position_code<=c)l=m;else r=m;}
        hi=l;
      }
      if(lo>hi || at(lo).position_code!=c || at(hi).position_code!=c)continue;
      // Within a fixed position code, |spring+kd*velocity| plus the
      // smaller dkd*|velocity-error| term is convex. kd>dkd, so its
      // minimum is at nominal cancellation (or the nearest endpoint).
      const double ep=(c+.5)*bin-12.5-q,vmax=available/dt;
      const double minimum=std::clamp((w-kp*ep/kd)/vmax,lo,hi);
      const auto m=at(minimum);
      if(m.position_code!=c || m.planning_bound>.70)continue;
      double chosen=hi;
      if(at(hi).planning_bound>.70) {
        double l=minimum,r=hi;
        for(int k=0;k<64;++k){const double mid=(l+r)/2.;
          if(at(mid).planning_bound<=.70)l=mid;else r=mid;}
        chosen=l;
      }
      auto p=at(chosen);
      if(p.position_code==c && p.planning_bound<=.70 && (!found || p.alpha>best.alpha)) {
        best=p;found=true;
      }
    }
    if(!found)fail("No feasible governor target without reversing progress");
    return best;
  }

  // Commit only after publication succeeds. Recompute the exact proposal:
  // discarded previews, forged outputs and duplicate commits consume nothing.
  void commit(const Input& in,const Proposal& p) {
    const auto wanted=preview(in);
    if(p.revision!=revision_ || p.index!=wanted.index ||
       p.position_code!=wanted.position_code || p.velocity_code!=wanted.velocity_code ||
       p.p_code!=wanted.p_code || p.alpha!=wanted.alpha || p.progress!=wanted.progress ||
       p.increment!=wanted.increment || p.nominal_increment!=wanted.nominal_increment ||
       p.position!=wanted.position || p.velocity!=wanted.velocity ||
       p.kp!=wanted.kp || p.kd!=wanted.kd || p.bound!=wanted.bound || p.age!=wanted.age ||
       p.planning_bound!=wanted.planning_bound || p.planning_age!=wanted.planning_age)
      fail("Governor proposal changed or belongs to an old revision");
    progress_=p.progress;last_index_=in.index;last_=in;committed_=true;++revision_;
  }
  void withdraw(){ended_=true;}
  double progress() const{return progress_;}
  std::uint64_t revision() const{return revision_;}

 private:
  [[noreturn]] static void fail(const char* m){throw std::invalid_argument(m);}
  int code(double progress) const {
    const long c=anchor_+even_round((-(clearance_+.047)+progress)/bin);
    if(c<0 || c>=65535)fail("Governor native position headroom");
    return static_cast<int>(c);
  }
  int anchor_,last_index_=begin_index;
  double clearance_,go_,progress_=0.;
  std::uint64_t epoch_,revision_=0;
  Input last_{};
  bool committed_=false,ended_=false;
};
} // namespace surface_research
