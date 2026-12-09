// Compile against the transformed, pinned controller core and its copied helper.
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <native_local_transient_reference.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;
using surface_research::NativeLocalTransientReference;
void near(double a,double b,double e=1e-12) {assert(std::abs(a-b)<e);}
template<class F> void rejects(F f) {bool yes=false;try{f();}catch(const std::invalid_argument&){yes=true;}assert(yes);}
int main() {
  NativeLocalTransientReference f;
  near(f.update(0,.2),0);
  for(int i=1;i<=200;++i) near(f.update(i*.002,.2),.02*(1-std::exp(-i*.002/.03)));
  const auto saved=f;
  rejects([&]{f.update(.399,.2);}); rejects([&]{f.update(.421,.2);});
  rejects([&]{f.update(.4,.1);});
  rejects([&]{f.update(.41,std::numeric_limits<double>::quiet_NaN());});
  rejects([&]{f.update(.41,50.001);});
  auto independent=saved;near(f.update(.41,-.2),independent.update(.41,-.2));
  f.reset();near(f.update(12,.4),0);
  NativeLocalTransientReference positive,negative;
  for(int i=0;i<=2000;++i) {
    const double t=i*.002, v=.2*std::sin(2*3.141592653589793*3*t);
    near(positive.update(t,v),-negative.update(t,-v));
  }
  unsigned cases=0;
  for(double va:{-.2,-.02,0.,.02,.2}) for(double vb:{-.2,-.02,0.,.02,.2})
  for(int direction:{-1,1}) for(double gain:{0.,.25,1.}) {
    Settings s;s.control_mode=ControlMode::DifferentialTorque;s.coupling_mode=CouplingMode::Bilateral;
    s.research_margin_064=true;s.stiffness=20.;s.local_damping=.5;s.coupling_damping=.25;
    s.direction=direction;s.research_native_transient=true;s.validate();near(native_gains(s).kd,1.1);
    std::array<Sample,2> samples{{{1.,.01,va,0.,1},{1.,0.,vb,0.,1}}};
    auto desired=shared_reference_targets(samples,{0.,0.},s);
    near(1.1*desired[0].v,.25*(va+direction*vb));
    near(1.1*desired[1].v,.25*(vb+direction*va));
    // Settled ideal low-pass velocities: DC nominal local resistance stays .5.
    desired[0].t=.1*va;desired[1].t=.1*vb;
    std::array<AxisLimits,2> limits{};
    const auto out=symmetric_targets(desired,samples,limits,s,gain);
    const double spring=.64*std::tanh(-20*.01/.64);
    near(out.raw_torque[0],spring-.5*va-.25*(va-direction*vb));
    near(out.raw_torque[1],-direction*spring-.5*vb-.25*(vb-direction*va));
    for(size_t i=0;i<2;++i) {
      const auto d=dm_motor::decode_mit(dm_motor::mit_frame(i+1,out.targets[i],limits[i].mapping),limits[i].mapping);
      near(out.estimated_torque[i],d.kd*(d.v-samples[i].velocity)+d.t);
      near(out.targets[i].kd,1.1*out.gain_scale);assert(d.kp==0.);
    }
    ++cases;
  }
  Settings s;s.control_mode=ControlMode::DifferentialTorque;s.research_margin_064=true;
  s.stiffness=20;s.local_damping=.5;s.coupling_damping=.25;s.research_native_transient=true;
  for(double k:{19.,21.,200.,1000.}) {auto x=s;x.stiffness=k;rejects([&]{x.validate();});}
  for(double b:{.4,.6}) {auto x=s;x.local_damping=b;rejects([&]{x.validate();});}
  auto x=s;x.nearest_feedforward=true;rejects([&]{x.validate();});
  x=s;x.control_mode=ControlMode::Native;rejects([&]{x.validate();});
  s.research_native_transient=false;near(native_gains(s).kd,1.);
  std::cout<<"Analytic step, mirror, rejection immutability/reset; "<<cases
    <<" actual-core nominal DC/encoded recovery cases; invalid selectors passed\n";
}
