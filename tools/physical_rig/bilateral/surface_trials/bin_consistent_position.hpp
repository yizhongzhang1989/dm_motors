#pragma once
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace surface_research {
// Causal quantized-report observer, not a physical encoder calibration.
// Predict the latent report position with that packet's bin-centered velocity,
// then project into its position-code interval. Subtract the fixed half-bin so
// the first output equals the ordinary decoded position and its captured origin.
// This bounds the output change from a raw report to half a position bin. No
// additional low-pass time constant, future data or motion-plan input is used.
class BinConsistentPosition {
 public:
  static constexpr double bin=25./65535.;
  double update(double time,double position,double velocity) {
    if(!std::isfinite(time)||time<0||!std::isfinite(position)||!std::isfinite(velocity))
      throw std::invalid_argument("Invalid bin-consistent observation");
    const double upper=position+bin;
    if(!std::isfinite(upper)||upper<=position)
      throw std::invalid_argument("Position cannot represent its quantization interval");
    if(!time_) {
      const double middle=position+bin/2;
      if(!std::isfinite(middle)||middle<=position||middle>=upper)
        throw std::invalid_argument("Position midpoint is unrepresentable");
      time_=time;raw_=position;velocity_=velocity;latent_=middle;value_=position;return value_;
    }
    const double dt=time-*time_;
    if(!std::isfinite(dt)||dt<0||dt>.020+1e-12)
      throw std::invalid_argument("Regressed or stale bin-consistent observation");
    if(dt==0) {
      if(position!=raw_||velocity!=velocity_)throw std::invalid_argument("Conflicting duplicate observation");
      return value_;
    }
    // Right-endpoint measured velocity is causal at this observation time.
    const double prediction=latent_+dt*velocity;
    if(!std::isfinite(prediction))throw std::overflow_error("Position prediction overflow");
    const double next=std::clamp(prediction,position,upper),value=next-bin/2;
    if(!std::isfinite(value))throw std::overflow_error("Position observer overflow");
    time_=time;raw_=position;velocity_=velocity;latent_=next;value_=value;return value_;
  }
  void reset(){time_.reset();raw_=velocity_=latent_=value_=0.;}
 private:
  std::optional<double> time_;
  double raw_{0},velocity_{0},latent_{0},value_{0};
};
}  // namespace surface_research
