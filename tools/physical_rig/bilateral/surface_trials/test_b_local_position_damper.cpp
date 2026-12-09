#include "b_local_position_damper.hpp"
#include <dm_motor_bilateral_control/bilateral.hpp>
#include <cassert>
#include <complex>
#include <iostream>
#include <limits>
using surface_research::BLocalPositionDamper;
using namespace dm_motor_bilateral_control;
void near(double a,double b,double tolerance=2e-12){assert(std::abs(a-b)<tolerance);}
template<class F>void rejects(F f){bool bad=false;try{f();}catch(const std::exception&){bad=true;}assert(bad);}
int main(){
  unsigned sine=0,energy=0,dc=0;
  constexpr double D=BLocalPositionDamper::damping,T=BLocalPositionDamper::tau;
  for(double frequency:{1.,6.,32.,80.}){
    BLocalPositionDamper f;const double dt=.002,w=2*std::acos(-1.)*frequency;
    const auto z=std::exp(std::complex<double>(0,w*dt));
    const auto sd=(2/dt)*(1.-1./z)/(1.+1./z),H=-D*sd/(1.+T*sd);
    for(int i=0;i<5000;++i){double t=i*dt;double force=f.update(.002*std::sin(w*t),t);
      if(i>1000){near(force,.002*std::imag(H*std::exp(std::complex<double>(0,w*t))));++sine;}}
  }
  BLocalPositionDamper f,mirror,shifted;f.update(0.,0.);mirror.update(0.,0.);shifted.update(-334.,0.);
  double t=0.,oldq=0.,oldr=0.,oldforce=0.;const double k=D/T;
  for(int i=1;i<=20000;++i){double dt=i%3==0?.007:i%3==1?.001:.003;t+=dt;
    double q=.002*std::sin(7*t)+.02*std::sin(.3*t);double force=f.update(q,t);
    near(mirror.update(-q,t),-force);near(shifted.update(q-334.,t),force,5e-12);
    double r=f.relative_position()-f.state(),mean=.5*(oldr+r);
    double work=.5*(oldforce+force)*(q-oldq),storage=.5*k*(r*r-oldr*oldr),loss=k*dt/T*mean*mean;
    near(work+storage+loss,0.,1e-15);assert(loss>=0.);oldr=r;oldforce=force;oldq=q;++energy;
  }
  f.reset();near(f.update(20.,1.),0.);auto twin=f;
  rejects([&]{f.update(21.,1.);});rejects([&]{f.update(20.,.99);});rejects([&]{f.update(20.,1.021);});
  rejects([&]{f.update(std::numeric_limits<double>::quiet_NaN(),1.002);});
  rejects([&]{f.update(20.,std::numeric_limits<double>::infinity());});
  near(f.update(20.,1.),0.);near(f.update(20.001,1.002),twin.update(20.001,1.002));
  f.reset();near(f.update(-334.,2.),0.);
  for(int i=1;i<=2000;++i)f.update(-334.,2.+i*.002);near(f.force(),0.);
  // At steady ramp the combined copied native/host controller recovers the
  // original nominal DC damping matrix. Check actual encoded torque separately.
  for(int direction:{-1,1})for(double va:{-.2,-.02,0.,.02,.2})for(double vb:{-.15,-.02,0.,.02,.15}){
    BLocalPositionDamper damper;damper.update(0.,0.);
    for(int i=1;i<=1000;++i)damper.update(vb*i*.002,i*.002);
    near(damper.force(),-D*vb);Settings s;s.control_mode=ControlMode::DifferentialTorque;
    s.research_half_b_native=true;s.research_margin_064=true;s.stiffness=500.;s.local_damping=.5;s.coupling_damping=.25;s.direction=direction;s.validate();
    std::array<Sample,2> samples{{{2.,0.,va,0.,1},{2.,vb*2.,vb,0.,1}}};
    auto desired=shared_reference_targets(samples,{0.,vb*2.},s);desired[1].t=damper.force();
    std::array<AxisLimits,2> limits{};const auto out=symmetric_targets(desired,samples,limits,s,1.);
    near(out.raw_torque[0],-.5*va-.25*(va-direction*vb));near(out.raw_torque[1],-.5*vb-.25*(vb-direction*va));
    near(out.raw_torque[0]*va+out.raw_torque[1]*vb,-.5*(va*va+vb*vb)-.25*std::pow(va-direction*vb,2));
    for(size_t a=0;a<2;++a){const auto v=dm_motor::decode_mit(dm_motor::mit_frame(1,out.targets[a],limits[a].mapping),limits[a].mapping);
      near(out.estimated_torque[a],v.kd*(v.v-samples[a].velocity)+v.t);assert(std::abs(out.estimated_torque[a]-out.raw_torque[a])<.006);}
    ++dc;
  }
  // A stopped position removes the extra local request, without clearing energy
  // on a live controller transition or adding a force discontinuity.
  f.reset();f.update(0.,0.);for(int i=1;i<=500;++i)f.update(.02*i*.002,i*.002);
  near(f.force(),-.01);for(int i=1;i<=500;++i)f.update(.02,1.+i*.002);near(f.force(),0.);
  std::cout<<sine<<" independent discrete-sine samples; "<<energy<<" irregular midpoint-energy/mirror/translation steps; "<<dc<<" DC/core-codec cases; reset, repeated/contradictory/stale/nonfinite samples and stopped decay passed\n";
}
