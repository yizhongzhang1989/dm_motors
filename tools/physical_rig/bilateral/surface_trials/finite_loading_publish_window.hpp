#pragma once
#include <cmath>
#include <stdexcept>
namespace surface_research {
// Keep the source alive until GO+26, but do not START a new DDS publication
// in its final1ms. A missed final tick holds the preceding target until the
// unchanged endpoint withdrawal; it is not replayed late. The reserve is not
// a scheduler bound: every actual publication return must still be checked.
struct FiniteLoadingPublishWindow {
  static constexpr double duration=26., reserve=.001;
  static bool may_begin(double start,double now) {
    if(!std::isfinite(start)||!std::isfinite(now)||start<0||now<start)
      throw std::invalid_argument("Invalid loading publication clock");
    return now<start+duration-reserve;
  }
  static bool completed_in_time(double start,double before,double after) {
    return std::isfinite(start)&&std::isfinite(before)&&std::isfinite(after)&&
      start>=0&&start<=before&&before<=after&&after<start+duration;
  }
};
}
