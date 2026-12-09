#include <dm_motor_bilateral_control/ordinary_k20_research_profile.hpp>
#include <dm_motor_bilateral_control/zero_start_spring.hpp>
#include <cassert>
#include <complex>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;

int main() {
  size_t tuples=0, responses=0, frequencies=0;
  // Dense coefficient/contract sweep includes the knots and fractional K.
  for (int tick=80;tick<=4000;++tick) {
    const double k=tick/4.;
    auto spring=SpringResponse::selected_surface_range(k);
    assert(spring.ratio()>0 && spring.ratio()<=1);
    assert(spring.transition_time()>=.5 && spring.transition_time()<=1.5);
    for (double B : {.25,.5,1.5}) for (double D : {0.,.25,.35}) {
      Settings s;s.control_mode=ControlMode::DifferentialTorque;
      s.coupling_mode=CouplingMode::Bilateral;s.stiffness=k;
      s.local_damping=B;s.coupling_damping=D;s.max_torque=0;
      s.friction_compensation_fraction=0;
      s.research_margin_064=true;
      ordinary_k20_research::Shape shape{spring.ratio(),spring.transition_time(),0.,.02,1.,.08};
      ordinary_k20_research::validate_requested(s,shape,500.,ordinary_k20_research::surface_zero_profile);
      assert(native_gains(s).kp==0 && std::abs(native_gains(s).kd-(B+2*D))<1e-14);
      ++tuples;
    }
  }
  // The new map is continuous at its three interior knots.
  for (double knot : {35.,300.,500.}) {
    assert(std::abs(SpringResponse::surface_range_high(knot-1e-8)-
                    SpringResponse::surface_range_high(knot+1e-8))<3e-8);
  }
  for (double bad : {19.999,1000.001,std::numeric_limits<double>::quiet_NaN(),
                     std::numeric_limits<double>::infinity()}) {
    bool rejected=false;
    try {SpringResponse::selected_surface_range(bad);} catch(const std::invalid_argument &) {rejected=true;}
    assert(rejected);
  }
  for (double k : {20.,35.,100.,300.,500.,750.,1000.}) {
    Settings s;s.stiffness=k;s.control_mode=ControlMode::DifferentialTorque;
    s.coupling_mode=CouplingMode::Bilateral;s.feedback_age=.02;
    for (int direction : {-1,1}) {
      s.direction=direction;
      auto spring=SpringResponse::selected_surface_range(k);
      std::array<dm_motor::Command,2> desired{};desired[0].p=8.;desired[1].p=-334.;
      CommonTimePositions q{};q.time=1.;q.position={8.+25./65535.,-334.};
      auto eval=[&]() {auto p=surface_research::zero_start_reference(spring,desired,q,s);
        return (q.position[0]-p[0].p)-direction*(q.position[1]-p[1].p);};
      assert(std::abs(eval())<1e-12 && spring.filtered()==0.);
      assert(std::abs(eval())<1e-12);
      for (int i=1;i<=20000;++i) {q.time=1.+i*.002;eval();}
      assert(std::abs(spring.output()-25./65535.)<1e-12);
      spring.reset();q.time=50.;assert(std::abs(eval())<1e-12);
      q.time=50.021;bool stale=false;
      try {eval();} catch (const std::invalid_argument &) {stale=true;}
      assert(stale);++responses;
    }
  }
  // Independent steady-state transfer-function oracle after a long warmup.
  // The Tustin frequency is used, not the implementation's recursion.
  for (double k : {20.,35.,100.,500.,750.,1000.}) for (double hz : {.05,3.,30.}) {
    auto spring=SpringResponse::selected_surface_range(k);
    const double dt=.002,pi=std::acos(-1.),w=2*pi*hz;
    const int warm=static_cast<int>(60*spring.transition_time()/dt);
    const int count=static_cast<int>(std::round(10/(hz*dt)));
    double xx=0,zz=0,xz=0,yx=0,yz=0;
    for (int i=0;i<warm+count;++i) {
      const double t=i*dt,x=std::sin(w*t),z=std::cos(w*t);
      const double y=spring.update(x,t,.02);
      if(i>=warm){xx+=x*x;zz+=z*z;xz+=x*z;yx+=y*x;yz+=y*z;}
    }
    const double det=xx*zz-xz*xz;
    const std::complex<double> measured((yx*zz-yz*xz)/det,(yz*xx-yx*xz)/det);
    const std::complex<double> jw(0,2/dt*std::tan(pi*hz*dt)*spring.transition_time());
    const auto expected=(1.+spring.ratio()*jw)/(1.+jw);
    assert(std::abs(measured-expected)<1e-8);++frequencies;
  }
  // K1000 coincides with the successful fixed candidate exactly; old low-K
  // factory remains untouched even where the new map deliberately differs.
  auto selected=SpringResponse::selected_surface_range(1000.);
  auto prior=SpringResponse::selected_k1000_hf75();
  for(int i=0;i<10000;++i) {
    double x=.0003*std::sin(.03*i);
    assert(selected.update(x,i*.002,.02)==prior.update(x,i*.002,.02));
  }
  assert(SpringResponse::selected_range(20.,true).ratio()==1.75);
  std::cout<<"{\"parameter_tuples\":"<<tuples<<",\"zero_DC_reset_gap_cases\":"<<responses
           <<",\"transfer_function_cases\":"<<frequencies<<",\"passed\":true}\n";
}
