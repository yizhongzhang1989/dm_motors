#include "slave_spring_assist.hpp"
#include <cassert>
#include <iostream>
#include <limits>

int main()
{
  using surface_research::slave_spring_assist;
  assert((slave_spring_assist(0.)==std::array<double,2>{0.,0.}));
  for (int i=-1000;i<=1000;++i) {
    const double s=i*.001, y=slave_spring_assist(s)[1];
    assert(slave_spring_assist(s)[0]==0.);
    assert(std::abs(y)<=.06 && s*y>=0.);
    assert(std::abs(y+slave_spring_assist(-s)[1])<1e-14);
    const double dy=slave_spring_assist(s+1e-6)[1]-y;
    assert(dy>=0. && dy<=.500001e-6);
  }
  // The added slope changes the B spring; it must not be described as the
  // unchanged unit-gain bilateral spring in any qualification report.
  for (double k:{20.,100.,500.,1000.}) {
    const double h=1e-9;
    const double slope=(k*h+slave_spring_assist(k*h)[1])/h;
    assert(std::abs(slope-1.5*k)<1e-6);
  }
  for (double bad:{std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()}) {
    bool caught=false;
    try {slave_spring_assist(bad);} catch (const std::invalid_argument &) {caught=true;}
    assert(caught);
  }
  std::cout << "zero, A isolation, bounds, sign, oddness, derivative, K endpoint static mapping, invalid inputs passed\n";
}
