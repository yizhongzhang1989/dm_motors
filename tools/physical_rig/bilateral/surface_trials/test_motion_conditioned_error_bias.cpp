#include "motion_conditioned_error_bias.hpp"
#include <cassert>
#include <limits>
#include <iostream>
using B = surface_research::MotionConditionedErrorBias;
void close(double a, double b) { assert(std::abs(a-b)<1e-10); }
template<class F> void rejects(F f) {
  try { f(); } catch (const std::exception&) { return; }
  assert(false);
}
int main() {
  B stationary;
  for (int i=0;i<=1000;++i) close(stationary.update(i*.002,0.,.01,0.,1).memory,0.);
  B moving;
  int permitted=0, integrated=0;
  const double error=B::deadzone+.001;
  for (int i=0;i<=300;++i) {
    const auto step=moving.update(i*.002,.02*i*.002,error,0.,1);
    permitted+=step.motion_proven;
    if(step.integrating)++integrated;
  }
  assert(permitted>200);
  close(moving.step().memory,integrated*.002*B::gain*.001);
  const double learned=moving.step().memory;
  // Historical zero-crossing reset must not recur inside the deadzone.
  for (int i=301;i<=400;++i)
    close(moving.update(i*.002,.02*i*.002,(i%2?1:-1)*B::bin,0.,1).memory,learned);
  // Moving into the blend decays memory rather than dropping it at weight>0.
  close(moving.update(.802,.01604,0.,.000001,1).memory,learned*std::exp(-.002/.1));
  close(moving.update(.804,.01608,0.,1.,1).memory,0.);
  B stop;
  for(int i=0;i<=250;++i) stop.update(i*.002,.02*i*.002,.01,0.,1);
  close(stop.step().memory,B::cap);
  double previous=stop.step().memory, decay_start=-1;
  for(int i=251;i<=550;++i) {
    auto step=stop.update(i*.002,.01,.01,0.,1);
    assert(step.memory>0. && step.memory<=previous+1e-12);
    if(step.memory<previous-1e-12) {
      if(decay_start<0)decay_start=i*.002;
      close(step.memory,previous*std::exp(-.002/B::contact_decay));
    }
    if(i*.002>=1.0)assert(step.memory<20./4095.);
    previous=step.memory;
  }
  assert(decay_start>=.5 && decay_start<=.6000000001);
  // New opposite motion after an unproven interval cannot retain wrong-sign bias.
  for(int i=551;i<=620;++i)stop.update(i*.002,.01-.02*(i*.002-1.1),-.01,0.,1);
  assert(stop.step().memory<=0.);
  B opposite;
  for(int i=0;i<=150;++i)opposite.update(i*.002,-.02*i*.002,-error,0.,-1);
  assert(opposite.step().memory>0. && opposite.step().motion_direction==-1);
  close(opposite.update(.302,-.00604,2.*B::deadzone,0.,-1).memory,0.);
  B quantized;
  for(int i=0;i<=300;++i)
    close(quantized.update(i*.002,(i%2)*B::bin,.01,0.,1).memory,0.);
  // Exact two-code progress remains eligible after subtraction of native
  // positions; the observed binary difference is just below 2*bin.
  B exact_codes;
  const double low=1000.*B::bin-12.5, high=1002.*B::bin-12.5;
  assert(std::abs((high-low)-B::deadzone)<1e-12);
  for(int i=0;i<=100;++i)exact_codes.update(i*.002,low+(high-low)*(i*.002/.1),error,0.,1);
  assert(exact_codes.step().motion_proven && exact_codes.step().memory>0.);
  B rollback;
  for(int i=0;i<=150;++i)rollback.update(i*.002,.02*i*.002,error,0.,1);
  const auto before=rollback.step();
  close(rollback.update(.3,.006,error,0.,1).memory,before.memory);
  rejects([&]{rollback.update(.3,.006,error+.001,0.,1);});
  rejects([&]{rollback.update(.4,.008,error,0.,1);});
  rejects([&]{rollback.update(.302,std::numeric_limits<double>::quiet_NaN(),error,0.,1);});
  close(rollback.step().memory,before.memory);
  auto advance=rollback.update(.302,.00604,error,0.,1);
  assert(advance.memory>before.memory);
  rollback.freeze_integration(before.memory);
  close(rollback.step().memory,before.memory);
  rollback.reset();close(rollback.step().memory,0.);
  assert(!rollback.step().motion_proven);
  std::cout<<"analytic integral, cap, deadzone, motion loss, blend, mirrored direction, stale/duplicate/invalid rollback and antiwindup passed\n";
}
