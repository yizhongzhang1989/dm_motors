#pragma once
#include <array>
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Research component only; no production selector or torque gate bypass.
// Uses returned A/B velocities at the host update, before the peer filter.
template<std::size_t Taps> class PhaseVelocityFIRExtended {
  static_assert(Taps==8 || Taps==16, "Validated tap counts only");
public:
  using Parameters = std::array<std::array<double, Taps-1>, 2>;
  using History = std::array<std::array<double, Taps>, 2>;
  explicit PhaseVelocityFIRExtended(const Parameters & parameters = {}) : parameters_(parameters) {
    for (const auto & axis : parameters_) {
      std::array<double, Taps> coefficients{};
      for (std::size_t j=0; j<Taps-1; ++j) {
        if (!std::isfinite(axis[j])) throw std::invalid_argument("Nonfinite FIR coefficient");
        coefficients[j]+=axis[j]; coefficients[j+1]-=axis[j];
      }
      double norm=0.;for (double value : coefficients) norm+=std::abs(value);
      if (!std::isfinite(norm) || norm*(100./4095.)>.1+1e-12)
        throw std::invalid_argument("FIR exceeds fixed one-velocity-bin torque bound");
    }
  }
  std::array<double,2> update(const std::array<double,2> & velocity, double time) {
    if (!std::isfinite(time) || (seen_ && (!(time>time_) || time-time_>.004+1e-12)))
      throw std::invalid_argument("Invalid FIR update clock");
    for (double value : velocity) if (!std::isfinite(value))
      throw std::invalid_argument("Invalid FIR velocity");
    auto next=history_;std::array<double,2> result{};
    for (std::size_t axis=0;axis<2;++axis) {
      if (!seen_) next[axis].fill(velocity[axis]);
      else {for (std::size_t j=Taps-1;j>0;--j) next[axis][j]=next[axis][j-1];next[axis][0]=velocity[axis];}
      for (std::size_t j=0;j<Taps-1;++j)
        result[axis]+=parameters_[axis][j]*(next[axis][j]-next[axis][j+1]);
      if (!std::isfinite(result[axis])) throw std::invalid_argument("Nonfinite FIR torque");
    }
    history_=next;time_=time;seen_=true;return result;
  }
  void reset() {history_={};time_=0.;seen_=false;}
  const History & history() const {return history_;}
  double time() const {return time_;}
private:
  Parameters parameters_{};History history_{};double time_{};bool seen_{};
};
}  // namespace surface_research
