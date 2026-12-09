#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <stdexcept>

namespace c_onset_probe {
// Additional support for the native-position witness, never an independent
// motion detector. Occupancy describes held reported velocity, not physical
// motion between samples. Device sampling delay/noise remain owner concerns.
class CompactMotion {
 public:
  struct Sample { double receive, position, velocity; uint64_t sequence; };
  struct Evidence { bool supported{}; double occupancy{}, positive_span{}, age{}; int positive_samples{}; };
  CompactMotion(double start, int direction) : start_(start), direction_(direction) {
    if (!std::isfinite(start) || start<0 || std::abs(direction)!=1)
      throw std::invalid_argument("compact support start/direction");
  }
  void observe(double receive, uint64_t sequence, double position, double velocity) {
    if (!std::isfinite(receive) || receive<0 || !sequence || !std::isfinite(position) || !std::isfinite(velocity))
      throw std::invalid_argument("finite positive-sequence compact support required");
    if (seen_) {
      if (sequence==last_.sequence) {
        if (receive!=last_.receive || position!=last_.position || velocity!=last_.velocity)
          throw std::invalid_argument("same compact support sequence changed payload");
        return;
      }
      if (sequence<last_.sequence || receive<=last_.receive)
        throw std::invalid_argument("compact support chronology");
    }
    if (seen_ && receive-last_.receive>=.020) { samples_.clear(); positive_count_=0; since_=0.; }
    last_={receive,position,velocity,sequence};seen_=true;samples_.push_back(last_);
    while (samples_.size()>128 || (samples_.size()>1 && samples_[1].receive<receive-.140)) samples_.pop_front();
    if (positive(last_)) {
      if (positive_count_++==0) since_=receive;
    } else { positive_count_=0; since_=0.; }
  }
  Evidence evidence(double now) const {
    if (!std::isfinite(now) || now<start_) throw std::invalid_argument("compact support decision time");
    Evidence out;
    if (!seen_) return out;
    out.age=now-last_.receive;
    if (out.age<0) throw std::invalid_argument("compact support from the future");
    out.positive_samples=positive_count_;
    out.positive_span=positive_count_ ? last_.receive-since_ : 0.;
    if (out.age>=.020 || samples_.front().receive>last_.receive-.100+1e-12) return out;
    const double begin=last_.receive-.100;
    double occupied=0.;
    for (size_t i=0;i+1<samples_.size();++i) {
      const double low=std::max(begin,samples_[i].receive),high=samples_[i+1].receive;
      if (high>low && positive(samples_[i])) occupied+=high-low;
    }
    out.occupancy=occupied/.100;
    out.supported=out.occupancy>=.90-1e-12 && positive_count_>=3 && out.positive_span>=.020-1e-12;
    return out;
  }
 private:
  bool positive(const Sample& s) const {
    return s.receive>=start_+.200 && direction_*(s.velocity+50./4095.)>=100./4095.-1e-12;
  }
  double start_,since_{};int direction_,positive_count_{};bool seen_{};
  Sample last_{};std::deque<Sample> samples_;
};
} // namespace c_onset_probe
