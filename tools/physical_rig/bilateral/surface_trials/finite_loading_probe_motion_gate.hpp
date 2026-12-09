#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace surface_research {
// Permission to begin a finite C diagnostic after observed opposing A/C
// motion. This is NOT proof of mechanical engagement, stiffness or force.
// Progress inputs are the existing causal 100ms loading-history increments.
class FiniteLoadingProbeMotionGate {
 public:
  struct Output {bool entered{},eligible{};double entry_elapsed{-1.},span{};unsigned distinct_pairs{};};
  Output update(double now,double elapsed,double sample_a,double sample_c,
      uint64_t count_a,uint64_t count_c,double centered_va,double centered_vc,
      double progress_a,double progress_c) {
    const std::array<double,8> values{now,elapsed,sample_a,sample_c,centered_va,centered_vc,progress_a,progress_c};
    for(double x:values)if(!std::isfinite(x))fail("nonfinite motion witness");
    if(withdrawn_||now<0||elapsed<0||elapsed>=26||sample_a<0||sample_c<0||
       sample_a>now||sample_c>now||now-sample_a>.020+1e-12||now-sample_c>.020+1e-12||
       !count_a||!count_c||
       (seen_&&(now<last_[0]||now-last_[0]>.020+1e-12||elapsed<last_[1]||
         sample_a<last_[2]||sample_c<last_[3]||count_a<count_a_||count_c<count_c_||
         (now==last_[0]&&(values!=last_||count_a!=count_a_||count_c!=count_c_)))))
      fail("motion witness chronology, identity or age");
    if(seen_&&now==last_[0])return output_;
    if(!output_.entered&&elapsed>=4.5)fail("no joint motion before diagnostic deadline");
    auto next=*this;
    const double velocity_bin=100./4095.,position_bin=25./65535.;
    // A pair outside the permission skew budget clears the pending witness;
    // it must not abort otherwise valid original native-position loading.
    const bool eligible=elapsed>=1.5 && std::abs(sample_a-sample_c)<=.005+1e-12 &&
      -centered_va>=velocity_bin-1e-12 &&
      centered_vc>=velocity_bin-1e-12 && -progress_a>=4*position_bin-1e-10 &&
      progress_c>=4*position_bin-1e-10;
    next.output_.eligible=eligible;
    if(!output_.entered) {
      if(!eligible){next.since_=-1.;next.output_.distinct_pairs=0;next.output_.span=0.;}
      else {
        if(since_<0){next.since_=now;next.output_.distinct_pairs=1;next.pair_a_=count_a;next.pair_c_=count_c;}
        else if(count_a>pair_a_&&count_c>pair_c_){++next.output_.distinct_pairs;next.pair_a_=count_a;next.pair_c_=count_c;}
        next.output_.span=now-next.since_;
        if(next.output_.span>=.008-1e-12&&next.output_.distinct_pairs>=5){next.output_.entered=true;next.output_.entry_elapsed=elapsed;}
      }
    }
    next.last_=values;next.count_a_=count_a;next.count_c_=count_c;next.seen_=true;
    *this=next;return output_;
  }
  void withdraw(){*this=FiniteLoadingProbeMotionGate();withdrawn_=true;}
 private:
  [[noreturn]]static void fail(const char* why){throw std::invalid_argument(why);}
  bool seen_{},withdrawn_{};std::array<double,8>last_{};
  uint64_t count_a_{},count_c_{},pair_a_{},pair_c_{};double since_{-1.};Output output_{};
};
} // namespace surface_research
