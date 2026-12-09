#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace surface_research {
// Finite diagnostic of the artificial C loader, not a bilateral controller.
// Before GO+1 the caller preserves the original native position/preload path.
// On entry the caller removes native P and supplies FF+P*(pd-q) from one
// already received complete C send snapshot. This matches that snapshot's
// full command, not an unknown future actuator state.
class FiniteLoadingTorqueProbe {
 public:
  static constexpr double begin=1., rise_end=1.05, hold_end=1.20, end=1.25;
  static constexpr double peak=.38, limit=.4, duration=26., max_gap=.020;
  static constexpr double native_d=327.*5./4095.;
  static constexpr double native_v=2047.*100./4095.-50.;
  // Compensation request for the native velocity-bin bias; subsequent FF
  // floor coding still leaves a small residual. It is not exact zero torque.
  static constexpr double resting_ff=-native_d*native_v;
  struct Output {double torque{}, entry_ff{};};
  Output update(double time,double elapsed,double snapshot_p_plus_ff) {
    if(!std::isfinite(time)||!std::isfinite(elapsed)||!std::isfinite(snapshot_p_plus_ff)||
       time<0||elapsed<begin||elapsed>=duration||std::abs(snapshot_p_plus_ff)>limit||withdrawn_||
       (seen_&&(time<time_||time-time_>max_gap+1e-12||elapsed<elapsed_||
         (time==time_&&(elapsed!=elapsed_||snapshot_p_plus_ff!=last_input_)))))
      throw std::invalid_argument("Invalid finite torque-probe phase, input or clock");
    if(seen_&&time==time_)return output_;
    if(!seen_ && elapsed>begin+max_gap+1e-12)
      throw std::invalid_argument("Missed finite torque-probe entry");
    const double entry=seen_?entry_ff_:snapshot_p_plus_ff;
    double torque=resting_ff;
    if(elapsed<rise_end)torque=entry+(peak-entry)*(elapsed-begin)/(rise_end-begin);
    else if(elapsed<hold_end)torque=peak;
    else if(elapsed<end)torque=peak+(resting_ff-peak)*(elapsed-hold_end)/(end-hold_end);
    if(!std::isfinite(torque)||std::abs(torque)>limit+1e-12)
      throw std::invalid_argument("Finite torque-probe FF bound");
    output_={torque,entry};entry_ff_=entry;time_=time;elapsed_=elapsed;last_input_=snapshot_p_plus_ff;seen_=true;
    return output_;
  }
  void withdraw(){*this=FiniteLoadingTorqueProbe();withdrawn_=true;}
 private:
  bool seen_{},withdrawn_{};
  double entry_ff_{},time_{},elapsed_{},last_input_{};
  Output output_{};
};
} // namespace surface_research
