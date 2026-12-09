#pragma once

// Position-only recent motion witness. RX timestamps are not device sample
// times. The owner must validate the native81 transaction and its freshness.
#include <cmath>
#include <cstdint>
#include <deque>
#include <stdexcept>

namespace c_onset_probe {
class OutputMotion {
 public:
  static constexpr double position_step = 25. / 65535.;
  static constexpr double long_window = .100, short_window = .020;
  static constexpr double minimum_speed = .020;
  struct Sample { double receive, position; uint64_t sequence; };
  struct Evidence {
    bool window{false}, sustained{false}, opposite{false};
    double receive{0}, long_receive{0}, short_receive{0};
    double long_progress{0}, short_progress{0};
    double long_rate{0}, short_rate{0}, since{0};
    int qualifying_samples{0};
  };

  OutputMotion(double start, int direction) : start_(start), direction_(direction) {
    if (!std::isfinite(start) || std::abs(direction) != 1)
      throw std::invalid_argument("output motion start and direction");
  }
  void observe(double receive, uint64_t sequence, double position) {
    if (!std::isfinite(receive) || !std::isfinite(position) || !sequence || receive < start_)
      throw std::invalid_argument("current finite output-position sample required");
    if (have_sample_) {
      if (sequence == last_.sequence) {
        if (receive != last_.receive || position != last_.position)
          throw std::invalid_argument("same output sequence changed payload");
        return;
      }
      if (sequence < last_.sequence || receive <= last_.receive)
        throw std::invalid_argument("output position chronology");
      if (receive - last_.receive >= .020) {
        samples_.clear(); count_ = 0; since_ = 0.;
      }
    } else { origin_ = position; have_sample_ = true; }
    last_ = {receive, position, sequence}; samples_.push_back(last_);
    while (samples_.size() > 128 ||
           (samples_.size() > 1 && samples_[1].receive < receive - .140))
      samples_.pop_front();
    evidence_ = {}; evidence_.receive = receive;
    if (receive < start_ + .200) return;
    evidence_.opposite = direction_ * (position - origin_) <= -4 * position_step;
    const Sample* older = nullptr; const Sample* recent = nullptr;
    for (const auto& sample : samples_) {
      if (sample.receive <= receive - long_window + 1e-12) older = &sample;
      if (sample.receive <= receive - short_window + 1e-12) recent = &sample;
    }
    if (older && recent) {
      const double long_dt = receive - older->receive, short_dt = receive - recent->receive;
      evidence_.long_receive = older->receive; evidence_.short_receive = recent->receive;
      evidence_.long_progress = direction_ * (position - older->position);
      evidence_.short_progress = direction_ * (position - recent->position);
      evidence_.long_rate = evidence_.long_progress / long_dt;
      evidence_.short_rate = evidence_.short_progress / short_dt;
      evidence_.window = long_dt < .120 && short_dt < .040 &&
        evidence_.long_progress >= 4 * position_step - 1e-12 &&
        evidence_.short_progress >= position_step - 1e-12 &&
        evidence_.long_rate >= minimum_speed - 1e-12 &&
        evidence_.short_rate >= minimum_speed - 1e-12;
    }
    if (evidence_.window) {
      if (count_++ == 0) since_ = receive;
      evidence_.sustained = count_ >= 3 && receive - since_ >= .020 - 1e-12;
    } else { count_ = 0; since_ = 0.; }
    evidence_.qualifying_samples = count_; evidence_.since = since_;
  }
  const Evidence& evidence() const { return evidence_; }
 private:
  double start_, origin_{0}, since_{0};
  int direction_, count_{0};
  bool have_sample_{false};
  Sample last_{};
  std::deque<Sample> samples_;
  Evidence evidence_{};
};
} // namespace c_onset_probe
