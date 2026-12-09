// Offline only: compile against the exact plan.hpp reported by the source ELF.
#include "plan.hpp"
#include <fstream>
#include <iostream>

int main(int argc, char **argv) {
  try {
    if (argc != 2) throw std::runtime_error("One plan path required");
    std::ifstream input(argv[1]);
    if (!input) throw std::runtime_error("Cannot open plan");
    const auto plan = rig_plan::parse(input);
    if (plan.duration != 26. || plan.axes.size() != 1 ||
        plan.axes.begin()->first != 3)
      throw std::runtime_error("Fixed26 release requires a C-only26s plan");
    const auto &knots = plan.axes.at(3);
    if (knots.size() != 13001)
      throw std::runtime_error("Expected the complete 500 Hz grid");
    for (size_t i = 0; i < knots.size(); ++i) {
      if (knots[i].time != static_cast<double>(i) / 500.)
        throw std::runtime_error("Incorrect 500 Hz sample time");
    }
    std::cout << "{\"passed\":true,\"rows\":13001,\"duration\":26,\"axis\":3}\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
