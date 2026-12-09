#include "inactive_spring_memory.hpp"
#include "dm_motor_bilateral_control/slow_spring_deadzone.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;
using surface_research::slow_spring_input;
constexpr double h=surface_research::slow_spring_deadzone_width;
static void near(double a,double b) {assert(std::abs(a-b)<2e-13);}

int main() {
  // Continuous, odd and monotone, including the boundary's two sides.
  for(int i=-1000;i<=1000;++i) {
    const double e=i*h/100.;
    near(slow_spring_input(-e),-slow_spring_input(e));
    assert(std::abs(slow_spring_input(e))<=std::abs(e));
    assert(slow_spring_input(e+h/100.)>=slow_spring_input(e));
    if(std::abs(e)<=h)assert(slow_spring_input(e)==0.);
  }
  for(double e:{-h,h})near(slow_spring_input(e),0.);
  for(double e:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    bool threw=false;try{slow_spring_input(e);}catch(const std::invalid_argument&){threw=true;}assert(threw);
  }
  Settings s;s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::Bilateral;s.feedback_age=.02;
  std::array<dm_motor::Command,2> desired{};desired[0].p=5.;desired[1].p=-334.;
  CommonTimePositions p{};
  for(double k:{20.,35.,100.,200.,500.,1000.}) {
    s.stiffness=k;
    for(int dir:{-1,1}) {
      s.direction=dir;
      auto response=SpringResponse::selected_overrun_range(k),plain=response;
      response.select_slow_spring_deadzone(true);
      double previous=0.,state=0.;std::optional<double> last;
      for(int i=0;i<5000;++i) {
        p.time=1.+i*.002;p.position={5.+.003*std::sin(i*.003),-334.};
        const double e=p.position[0]-desired[0].p;
        auto out=surface_research::inactive_spring_reference(response,desired,p,s,1.);
        auto old=surface_research::inactive_spring_reference(plain,desired,p,s,1.);
        if(last) {
          const double a=(p.time-*last)/(2*response.transition_time());
          const double x=response.ratio()==1. ? e:slow_spring_input(e);
          const double xp=response.ratio()==1. ? previous:slow_spring_input(previous);
          state=((1-a)*state+a*(x+xp))/(1+a);
          near(response.output(),response.ratio()*e+(1-response.ratio())*state);
          previous=e;
        } else assert(response.output()==0.);
        near(response.filtered(),state);last=p.time;
        if(response.ratio()==1.)assert(out[0].p==old[0].p && out[1].p==old[1].p && response.filtered()==plain.filtered());
      }
      // Exact duplicate does not advance. Stale observation cannot clear memory.
      const auto saved=response;
      surface_research::inactive_spring_reference(response,desired,p,s,1.);
      assert(response.output()==saved.output() && response.filtered()==saved.filtered());
      p.time+=.021;bool threw=false;
      try{surface_research::inactive_spring_reference(response,desired,p,s,0.);}catch(const std::invalid_argument&){threw=true;}
      assert(threw && response.filtered()==saved.filtered());
      // Reset preserves selection; this branch is retired in the same inactive region.
      response.reset();assert(response.slow_spring_deadzone_selected());
      p.time+=1.;surface_research::inactive_spring_reference(response,desired,p,s,0.);
      assert(response.output()==0. && response.filtered()==0.);
    }
    // Constant-error limit and actual small/large-error DC slopes. These are
    // intended costs, not a test pretending the linear K is unchanged.
    for(double e:{-.002,-h/2.,0.,h/2.,.002}) {
      auto a=SpringResponse::selected_overrun_range(k);a.select_slow_spring_deadzone(true);
      a.update(0.,0.,.02);
      for(int i=1;i<=20000;++i)a.update(e,i*.002,.02);
      const double want=a.ratio()*e+(1-a.ratio())*slow_spring_input(e);
      near(a.output(),want);
    }
  }
  auto selected=SpringResponse::selected_overrun_range(1000.);selected.select_slow_spring_deadzone(true);
  selected.update(.002,1.,.02);
  near(selected.filtered(),.002-h);
  near(selected.output(),.05*.002+.95*(.002-h));
  bool threw=false;try{selected.select_slow_spring_deadzone(false);}catch(const std::logic_error&){threw=true;}assert(threw);
  SpringResponse parallel(.025,.5,60.,.04);threw=false;
  try{parallel.select_slow_spring_deadzone(true);}catch(const std::logic_error&){threw=true;}assert(threw);
  std::cout<<"Slow input symmetry/continuity, causal Tustin, K20/K35 parity, DC cost, reset and clock checks passed\n";
}
