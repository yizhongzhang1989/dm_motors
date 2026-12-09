#include "coupling_extension_increment.hpp"
#include <iostream>
#include <limits>
#include <vector>

void check(bool b) {if (!b) throw std::runtime_error("Extension identity failed");}
int main() {
  size_t count = 0;
  for (double offset : {0., .010704476340886311, -.010704476340886311, 14.}) {
    for (double gap : {0., .010704476340886311}) {
      const double lo = offset-gap, hi = offset+gap;
      const std::vector<double> values{lo-.1, std::nextafter(lo, -INFINITY), lo,
        std::nextafter(lo, INFINITY), offset, std::nextafter(hi, -INFINITY), hi,
        std::nextafter(hi, INFINITY), hi+.1};
      for (double q0 : values) for (double q1 : values) {
        const auto e = surface_research::extension_increment(q0,q1,offset,gap);
        check(std::isfinite(e.fraction) && e.fraction >= 0 && e.fraction <= 1);
        if ((q0<lo && q1<lo)||(q0>hi && q1>hi)) {
          check(e.fraction==1 && e.dx==q1-q0);
        }
        const long double x0=q0<lo? (long double)q0-lo : q0>hi? (long double)q0-hi : 0;
        const long double x1=q1<lo? (long double)q1-lo : q1>hi? (long double)q1-hi : 0;
        check(std::abs((long double)e.dx-(x1-x0))<=2e-15L);
        const auto reverse=surface_research::extension_increment(q1,q0,offset,gap);
        check(reverse.dx==-e.dx && reverse.fraction==e.fraction);
        ++count;
      }
    }
  }
  // Regression: tiny negative motion at the lower edge whose offset equals gap.
  auto tiny=surface_research::extension_increment(-1e-15,-1.0000001e-15,.010704476340886311,.010704476340886311);
  check(tiny.fraction==1);
  std::cout << "{\"cases\":" << count+1 << ",\"passed\":true}\n";
}
