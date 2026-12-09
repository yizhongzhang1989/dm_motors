#include "finite_loading_damping_allocation.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using Servo=surface_research::FiniteLoadingDampingAllocation;
template<class F> void rejects(F f){bool caught=false;try{f();}catch(const std::invalid_argument&){caught=true;}assert(caught);}
int main(){
  Servo old(true,true),allocated(true,true,true),faulted(true,true,true);
  const double seed=.35659290820655026;
  auto initial=allocated.update(10.,1.,seed,10.,0.,0.);
  old.update(10.,1.,seed,10.,0.,0.);faulted.update(10.,1.,seed,10.,0.,0.);
  assert(initial.torque==seed && initial.native_d_code==327 && initial.allocation_ff==0.);
  rejects([&]{faulted.update(10.021,1.021,seed,10.021,0.,0.);});
  rejects([&]{faulted.update(10.002,1.002,seed,9.999,0.,0.);});
  int previous_code=327;double previous=seed;
  for(int k=1;k<=2000;++k) {
    double dt=.002*k,q=.02*dt;
    auto a=old.update(10.+dt,1.+dt,seed,10.+dt,q,q);
    auto b=allocated.update(10.+dt,1.+dt,seed,10.+dt,q,q);
    auto c=faulted.update(10.+dt,1.+dt,seed,10.+dt,q,q);
    assert(b.native_d_code>=previous_code && b.native_d_code<=655);
    if(k==100)assert(b.native_d_code==490 || b.native_d_code==491);
    if(k>=200)assert(b.native_d_code==655);
    assert(b.torque==c.torque && b.allocated_damping==c.allocated_damping);
    assert(b.measured_velocity==a.measured_velocity && b.reference_velocity==a.reference_velocity);
    assert(b.integral_state==a.integral_state);
    const double vd=Servo::native_velocity,vm=b.measured_velocity;
    const double force_old=a.unlimited+327.*5./4095.*(vd-vm);
    const double force_new=b.unlimited+b.native_d_code*5./4095.*(vd-vm);
    // Algebraic equal-velocity check only, not a delayed-system prediction.
    assert(std::abs(force_old-force_new)<2e-16);
    assert(std::abs(b.allocation_ff-b.allocated_damping*(vm-vd))<1e-16);
    assert(std::abs(b.torque)<=.6 && std::abs(b.torque-previous)<=5.*.002+1e-12);
    assert(faulted.update(10.+dt,1.+dt,seed,10.+dt,q,q).torque==b.torque);
    previous=b.torque;previous_code=b.native_d_code;
  }
  allocated.withdraw();rejects([&]{allocated.update(14.002,5.002,0.,14.002,.08,.08);});
  Servo excessive(true,true,true);rejects([&]{excessive.update(0.,1.,.401,0.,0.,0.);});
  std::cout<<"D327 entry, bounded monotonic D655 allocation, DC identity, rollback and withdrawal passed\n";
}
