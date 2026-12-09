#include <contact_motion_detector.hpp>
#include <contact_motion_margin.hpp>
#include <cassert>
#include <iostream>

template<class Detector, class Observation>
int exercise()
{
  int checked = 0;
  for (bool lower : {false, true}) {
    for (int scenario = 0; scenario < 4; ++scenario) {
      Detector detector(100., lower);
      const double boundary = lower ? -334.6788941127536 : -328.99147517605803;
      const double begin = scenario == 0 ? 112.5 : scenario == 2 ? 126. : 112.8;
      const bool active = scenario != 3;
      const bool expected = scenario == 1;
      detector.observe(Observation{2, 1, 101., 101.0001, boundary, true, true});
      double first = -1.;
      for (int j = 0; j < 120; ++j) {
        for (int axis = 1; axis <= 3; ++axis) {
          const double t = begin + j*.002;
          const double sign = (lower ? 1. : -1.) * (axis == 3 ? -1. : 1.);
          const double q = (axis == 2 ? boundary : 0.) + sign*(3+j/3.)*25./65535.;
          const auto & event = detector.observe(Observation{
            axis, static_cast<uint64_t>(100+j), t, t+axis*.0001, q, true, active});
          if (event && first < 0.) first = event->host_time;
        }
      }
      assert((first >= 0.) == expected);
      if (expected) assert(first >= 113. && first < 113.003);
      ++checked;
    }
  }
  return checked;
}

int main()
{
  const int count = exercise<contact_motion::Detector, contact_motion::Observation>() +
    exercise<contact_motion_margin::Detector, contact_motion_margin::Observation>();
  std::cout << "held phase C++ cases passed: " << count << '\n';
}
