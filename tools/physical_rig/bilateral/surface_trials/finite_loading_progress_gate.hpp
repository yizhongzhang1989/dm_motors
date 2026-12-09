#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace surface_research {
// Finite diagnostic permission from received position progress. Intermittent
// motion can qualify; this is not proof of contact, force or continuous motion.
class FiniteLoadingProgressGate {
 public:
  struct Output {
    bool entered{}, eligible{};
    double entry_elapsed{-1.}, span{};
    unsigned distinct_pairs{};
    double progress_a{}, progress_c{}, window_a{}, window_c{};
  };
  Output update(double now, double elapsed, double sample_a, double sample_c,
      uint64_t count_a, uint64_t count_c, double centered_va, double centered_vc,
      double progress100_a, double progress100_c, double q_a, double q_c) {
    const std::array<double,10> values{now,elapsed,sample_a,sample_c,
      centered_va,centered_vc,progress100_a,progress100_c,q_a,q_c};
    for (double x:values) if (!std::isfinite(x)) fail("nonfinite progress witness");
    if (withdrawn_ || now<0 || elapsed<0 || elapsed>=26 || sample_a<0 || sample_c<0 ||
        sample_a>now || sample_c>now || now-sample_a>.020+1e-12 || now-sample_c>.020+1e-12 ||
        !count_a || !count_c ||
        (seen_ && (now<last_[0] || now-last_[0]>.020+1e-12 || elapsed<last_[1] ||
          sample_a<last_[2] || sample_c<last_[3] || count_a<count_a_ || count_c<count_c_ ||
          (count_a==count_a_ && (sample_a!=last_[2] || q_a!=last_[8] || centered_va!=last_[4])) ||
          (count_c==count_c_ && (sample_c!=last_[3] || q_c!=last_[9] || centered_vc!=last_[5])) ||
          (now==last_[0] && (values!=last_ || count_a!=count_a_ || count_c!=count_c_)))))
      fail("progress witness chronology, identity or age");
    if (seen_ && now==last_[0]) return output_;
    if (!output_.entered && elapsed>=4.5) fail("no recent joint progress before diagnostic deadline");

    auto next=*this; // Rejected calls must not partially advance either history.
    const auto a=next.a_.update(sample_a,count_a,q_a);
    const auto c=next.c_.update(sample_c,count_c,q_c);
    next.output_.progress_a=a.progress; next.output_.progress_c=c.progress;
    next.output_.window_a=a.span; next.output_.window_c=c.span;
    constexpr double bin=25./65535.;
    const bool eligible=elapsed>=1.5 && std::abs(sample_a-sample_c)<=.005+1e-12 &&
      centered_va<=1e-12 && centered_vc>=-1e-12 &&
      -progress100_a>=4*bin-1e-10 && progress100_c>=4*bin-1e-10 &&
      a.covered && c.covered && -a.progress>=bin-1e-10 && c.progress>=bin-1e-10;
    next.output_.eligible=eligible;
    if (!output_.entered) {
      if (!eligible) {
        next.since_=-1.; next.output_.distinct_pairs=0; next.output_.span=0.;
      } else {
        if (since_<0) {
          next.since_=now; next.output_.distinct_pairs=1;
          next.pair_a_=count_a; next.pair_c_=count_c;
        } else if (count_a>pair_a_ && count_c>pair_c_) {
          ++next.output_.distinct_pairs; next.pair_a_=count_a; next.pair_c_=count_c;
        }
        next.output_.span=now-next.since_;
        if (next.output_.span>=.008-1e-12 && next.output_.distinct_pairs>=5) {
          next.output_.entered=true; next.output_.entry_elapsed=elapsed;
        }
      }
    }
    next.last_=values; next.count_a_=count_a; next.count_c_=count_c; next.seen_=true;
    *this=next; return output_;
  }
  void withdraw() { *this=FiniteLoadingProgressGate(); withdrawn_=true; }
 private:
  [[noreturn]] static void fail(const char* why) { throw std::invalid_argument(why); }
  struct Window {
    struct Sample { double time{}, q{}; uint64_t count{}; };
    struct Progress { bool covered{}; double progress{}, span{}; };
    std::array<Sample,64> samples{};
    unsigned size{};
    Progress update(double t,uint64_t n,double q) {
      if (!size || n!=samples[size-1].count) {
        if (size && t<=samples[size-1].time) fail("new feedback count without advancing time");
        // Keep the last sample on/before the cut. No interpolation, future
        // sample or padded startup history can manufacture a full window.
        const double cut=t-.020;
        unsigned remove=0;
        while (remove+1<size && samples[remove+1].time<=cut+1e-12) ++remove;
        for (unsigned i=remove;i<size;++i) samples[i-remove]=samples[i];
        size-=remove;
        if (size==samples.size()) fail("progress history capacity");
        samples[size++]={t,q,n};
      }
      const double span=t-samples[0].time;
      const bool covered=span>=.020-1e-12 && span<=.024+1e-12;
      return {covered,covered?q-samples[0].q:0.,span};
    }
  };
  bool seen_{}, withdrawn_{};
  std::array<double,10> last_{};
  uint64_t count_a_{},count_c_{},pair_a_{},pair_c_{};
  double since_{-1.}; Output output_{};
  Window a_{},c_{};
};
} // namespace surface_research
