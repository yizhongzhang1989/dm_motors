// Read-only stream harness; never links ROS or motor libraries.
#include "contact_motion_detector.hpp"
#include <iomanip>
#include <iostream>
#include <string>

int main(int argc, char ** argv) {
  try {
    if (argc != 3 || (std::string(argv[2]) != "lower" && std::string(argv[2]) != "upper"))
      throw std::invalid_argument("Require GO lower|upper; rows on stdin");
    contact_motion::Detector detector(std::stod(argv[1]), std::string(argv[2]) == "lower");
    contact_motion::Observation o{};
    std::cout << std::setprecision(17);
    while (std::cin >> o.axis >> o.sequence >> o.receive >> o.arrival >> o.position >> o.valid >> o.active) {
      const auto & event = detector.observe(o);
      if (!event) continue;
      std::cout << event->host_time << ' ' << event->relative_time << ' ' << event->clearance_mrad;
      for (const auto & a : event->axes)
        std::cout << ' ' << a.samples << ' ' << a.delta_mrad << ' ' << a.last_age_ms
          << ' ' << a.last_count << ' ' << a.latest_host_time;
      std::cout << '\n'; return 0;
    }
    if (!std::cin.eof()) throw std::invalid_argument("Malformed observation stream");
    std::cout << "none\n"; return 0;
  } catch (const std::exception & e) {std::cerr << e.what() << '\n'; return 2;}
}
