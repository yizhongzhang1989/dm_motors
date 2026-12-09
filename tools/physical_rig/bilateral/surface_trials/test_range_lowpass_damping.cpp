// Compile against the transformed, pinned controller core and its copied helper.
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <own_lowpass_damping_reference.hpp>
#include <dm_motor_bilateral_control/slave_overrun_brake.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;
using surface_research::OwnLowpassDampingReference;
void near(double a,double b,double e=1e-12) {assert(std::abs(a-b)<e);}
template<class F> void rejects(F f) {bool yes=false;try{f();}catch(const std::invalid_argument&){yes=true;}assert(yes);}
int main() {
  OwnLowpassDampingReference f;
  near(f.update(0,.2),0);
  for(int i=1;i<=200;++i) near(f.update(i*.002,.2),-.04*(1-std::exp(-i*.002/.03)));
  const auto saved=f;
  rejects([&]{f.update(.399,.2);}); rejects([&]{f.update(.421,.2);});
  rejects([&]{f.update(.4,.1);});
  rejects([&]{f.update(.41,std::numeric_limits<double>::quiet_NaN());});
  rejects([&]{f.update(.41,50.001);});
  auto independent=saved;near(f.update(.41,-.2),independent.update(.41,-.2));
  f.reset();near(f.update(12,.4),0);
  OwnLowpassDampingReference positive,negative;
  for(int i=0;i<=2000;++i) {
    const double t=i*.002, v=.2*std::sin(2*3.141592653589793*3*t);
    near(positive.update(t,v),-negative.update(t,-v));
  }
  unsigned cases=0;
  for(double stiffness:{20.,20.25,50.,100.,200.,500.,999.5,1000.})
  for(double budget:{0.,.3})
  for(double va:{-.2,-.02,0.,.02,.2}) for(double vb:{-.2,-.02,0.,.02,.2})
  for(int direction:{-1,1}) for(double gain:{0.,.25,1.}) {
    Settings s;s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::Bilateral;
    s.research_margin_064=true;s.research_overrun_range=true;s.research_slave_overrun_brake=true;s.friction_compensation_fraction=0.;s.stiffness=stiffness;s.max_torque=budget;s.local_damping=.5;s.coupling_damping=.25;
    s.direction=direction;s.research_range_native_lowpass=true;s.validate();near(native_gains(s).kd,.8);
    std::array<Sample,2> samples{{{1.,.01,va,0.,1},{1.,0.,vb,0.,1}}};
    auto desired=shared_reference_targets(samples,{0.,0.},s);
    near(.8*desired[0].v,.25*(va+direction*vb));
    near(.8*desired[1].v,.25*(vb+direction*va));
    // Settled ideal low-pass velocities: DC nominal local resistance stays .5.
    desired[0].t=-.2*va;desired[1].t=-.2*vb;
    std::array<AxisLimits,2> limits{};limits[0].mapping.v=limits[1].mapping.v=50.;
    const auto out=symmetric_targets(desired,samples,limits,s,gain);
    const double spring=.64*std::tanh(-stiffness*.01/.64);
    near(out.raw_torque[0],spring-.5*va-.25*(va-direction*vb));
    const double brake=slave_overrun_brake(va+50./4095.,vb+50./4095.,direction,100./4095.);
    near(out.raw_torque[1],-direction*spring-.5*vb-.25*(vb-direction*va)+brake);
    for(size_t i=0;i<2;++i) {
      const auto d=dm_motor::decode_mit(dm_motor::mit_frame(i+1,out.targets[i],limits[i].mapping),limits[i].mapping);
      near(out.estimated_torque[i],d.kd*(d.v-samples[i].velocity)+d.t);
      near(out.targets[i].kd,.8*out.gain_scale);assert(d.kp==0.);
      if(budget>0)assert(std::abs(out.estimated_torque[i])<=budget+1e-9);
      if(out.gain_scale==1)near(d.kd,655.*5./4095.);
    }
    ++cases;
  }
  Settings s;s.control_mode=ControlMode::DifferentialTorque;s.research_margin_064=true;
  s.research_overrun_range=true;s.research_slave_overrun_brake=true;s.friction_compensation_fraction=0.;
  s.stiffness=20;s.local_damping=.5;s.coupling_damping=.25;s.research_range_native_lowpass=true;
  for(double k:{19.,1000.01,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {auto x=s;x.stiffness=k;rejects([&]{x.validate();});}
  for(double b:{.4,.6}) {auto x=s;x.local_damping=b;rejects([&]{x.validate();});}
  auto x=s;x.nearest_feedforward=true;rejects([&]{x.validate();});
  x=s;x.control_mode=ControlMode::Native;rejects([&]{x.validate();});
  s.research_range_native_lowpass=false;near(native_gains(s).kd,1.);
  std::cout<<"Analytic step, mirror, rejection immutability/reset; "<<cases
    <<" actual-core nominal DC/encoded recovery cases; invalid selectors passed\n";
}
