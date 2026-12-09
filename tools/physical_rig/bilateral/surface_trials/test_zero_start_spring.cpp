#include "zero_start_spring.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace dm_motor_bilateral_control;
using surface_research::zero_start_reference;
int main() {
  size_t checks=0;
  for(double k : {20.,35.,100.,300.,500.,750.,1000.}) {
    Settings s;s.stiffness=k;s.control_mode=ControlMode::DifferentialTorque;
    s.coupling_mode=CouplingMode::Bilateral;s.feedback_age=.02;
    for(int dir : {-1,1}) {s.direction=dir;
      auto response=SpringResponse::selected_range(k,true);
      std::array<dm_motor::Command,2> desired{};desired[0].p=8.;desired[1].p=-334.;
      CommonTimePositions q{};q.time=1.;q.position={8.+25./65535.,-334.};
      auto evaluate=[&](auto & r) {auto p=zero_start_reference(r,desired,q,s);
        return (q.position[0]-p[0].p)-dir*(q.position[1]-p[1].p);};
      assert(std::abs(evaluate(response))<1e-12);assert(response.filtered()==0.);
      // Same acquisition cannot advance memory or turn the first-zero into DC force.
      assert(std::abs(evaluate(response))<1e-12);
      for(int i=1;i<=20000;++i) {q.time=1.+i*.002;evaluate(response);}
      assert(std::abs(response.output()-(25./65535.))<1e-12);
      response.reset();q.time=50.;assert(std::abs(evaluate(response))<1e-12);
      q.time=50.021;bool threw=false;try{evaluate(response);}catch(const std::invalid_argument &){threw=true;}assert(threw);
      response.reset();q.time=60.;q.position={8.,-334.};auto original=SpringResponse::selected_range(k,true);
      // When startup error really is zero, every subsequent reference is bit-identical.
      for(int i=0;i<2000;++i) {
        q.time=60.+i*.002;q.position[0]=8.+(i? .0004*std::sin(i*.03):0.);
        auto x=zero_start_reference(response,desired,q,s);auto y=original.reference(desired,q,s);
        assert(x[0].p==y[0].p && x[1].p==y[1].p);
      }
      ++checks;
    }
  }
  std::cout<<checks<<" gain/direction combinations, firstzero/DC/reset/gap and original-response parity passed\n";
}
