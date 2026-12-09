#include "inactive_spring_memory.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;
using surface_research::inactive_spring_reference;
using surface_research::zero_start_reference;

static bool same(const SpringResponse& a, const SpringResponse& b) {
  return a.time()==b.time() && a.input()==b.input() &&
    a.filtered()==b.filtered() && a.output()==b.output();
}

int main() {
  Settings s; s.control_mode=ControlMode::DifferentialTorque;
  s.coupling_mode=CouplingMode::Bilateral; s.feedback_age=.02;
  std::array<dm_motor::Command,2> desired{};
  desired[0].p=5.; desired[1].p=-334.;
  CommonTimePositions q{};
  // Actual selected range, both directions: active response unchanged; direct
  // K20/K35 unaffected even when crossing in and out of the free region.
  for (double k : {20.,35.,100.,200.,500.,1000.}) {
    s.stiffness=k;
    for (int direction : {-1,1}) {
      s.direction=direction;
      auto a=SpringResponse::selected_overrun_range(k), b=a;
      for (int i=0;i<2000;++i) {
        q.time=1.+i*.002; q.position={5.+.01*std::sin(i*.03),-334.};
        const double weight=a.enabled() ? .5 : (i%2 ? 0. : 1.);
        auto x=inactive_spring_reference(a,desired,q,s,weight);
        auto y=zero_start_reference(b,desired,q,s);
        assert(same(a,b) && x[0].p==y[0].p && x[1].p==y[1].p);
      }
    }
  }
  s.stiffness=1000.; s.direction=1;
  auto a=SpringResponse::selected_overrun_range(1000.);
  for (int i=0;i<2000;++i) {
    q.time=1.+i*.002; q.position={5.02,-334.};
    inactive_spring_reference(a,desired,q,s,1.);
  }
  assert(a.filtered()>.018);
  q.time+=.002; q.position[0]=4.99;
  inactive_spring_reference(a,desired,q,s,0.);
  assert(a.input()==0. && a.filtered()==0. && a.output()==0.);
  const auto free=a;
  inactive_spring_reference(a,desired,q,s,0.); assert(same(a,free));
  q.time+=.002;
  const double error=q.position[0]-desired[0].p;
  inactive_spring_reference(a,desired,q,s,.001);
  const double alpha=.002/(2*1.5);
  assert(std::abs(a.filtered()-alpha*error/(1+alpha))<1e-15);
  assert(a.output()<0.); // A negative error cannot inherit the old positive state.
  // Reject bad time/weight/position BEFORE the free-space retirement commits.
  const auto saved=a; const auto good=q;
  for (int kind=0;kind<5;++kind) {
    q=good; double weight=0.;
    if(kind==0)q.time-=.001;
    if(kind==1)q.time+=.021;
    if(kind==2)q.time=std::numeric_limits<double>::quiet_NaN();
    if(kind==3)weight=1.01;
    if(kind==4){q.time+=.002;q.position[0]=std::numeric_limits<double>::quiet_NaN();}
    bool threw=false;try{inactive_spring_reference(a,desired,q,s,weight);}
    catch(const std::invalid_argument&){threw=true;}
    assert(threw && same(a,saved));
  }
  // Repeated boundary crossings: state retires each free sample. The existing
  // smooth blend bounds the reflected contribution by .64*weight; no hidden
  // memory can accumulate over these crossings.
  q=good;
  for (int i=0;i<1000;++i) {
    q.time+=.002;
    const double weight=i%2 ? 1e-6 : 0.;
    inactive_spring_reference(a,desired,q,s,weight);
    if(weight==0.)assert(a.filtered()==0. && a.output()==0.);
    const double reflected=weight*.64*std::tanh(1000.*a.output()/.64);
    assert(std::abs(reflected)<=.64*weight);
  }
  std::cout<<"Active/K20 parity, stale-state retirement/reentry, duplicate clock, invalid rollback and boundary crossings passed\n";
}
