#pragma once
#include "master_progress_hold.hpp"

namespace surface_research {
// Model-only counterpart of the reviewed finite progress filter. Confirmed A
// displacement selects a bounded B-only target; B motion cannot renew it. The
// contained filter has identical causal timing, expiry and input validation.
// This remains active assistance and changes dynamic force reflection.
class SlaveProgressHold {
 public:
  void reset() {history_.reset();}
  double output() const {return history_.output();}
  double last_event() const {return history_.last_event();}
  std::uint64_t events() const {return history_.events();}
  std::array<double,2> update(double time,double position_a,int direction) {
    const auto value=history_.update(time,position_a,direction);
    return {0.,value[0]};
  }
 private:
  MasterProgressHold history_;
};
}  // namespace surface_research
