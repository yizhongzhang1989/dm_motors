#include <dm_motor_bilateral_control/spring_response.hpp>
#include <dm_motor_bilateral_control/filtered_net_detector.hpp>
#include <cassert>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <limits>
using namespace dm_motor_bilateral_control;
using surface_research::filtered_net_detector;
void near(double a,double b) {assert(std::abs(a-b)<1e-11);}
template<class F> void rejects(F f) {
  bool bad=false;try {f();}catch(const std::exception&) {bad=true;}assert(bad);
}
double encoded_ff(double value) {
  dm_motor::Mapping map;
  return dm_motor::decode_mit(dm_motor::mit_frame(1,{0.,0.,0.,0.,value},map),map).t;
}
int main(int argc,char **argv) {
  std::cout<<std::setprecision(17);constexpr double h=25./65535.;size_t laws=0;
  for(double state:{-.003,-.0002,0.,.0002,.003})for(double play:{-.005,0.,.005})
  for(double error:{-4*h,-2*h,-h,0.,h,2*h,4*h})for(double dt:{.0001,.002,.02}) {
    const double detector=play*.7;
    auto step=filtered_net_detector(state,error,play,detector,dt);
    auto mirror=filtered_net_detector(-state,-error,-play,-detector,dt);
    near(step.memory,-mirror.memory);near(step.play,-mirror.play);near(step.detector,-mirror.detector);
    near(step.detector,detector-std::expm1(-dt/.008)*(error-detector));
    assert(std::abs(step.memory)<=std::abs(state)&&std::abs(step.play-step.detector)<=h+1e-15);
    auto reference=surface_research::net_unloading_memory(state,step.detector,play);
    assert(reference.memory==step.memory&&reference.play==step.play);++laws;
  }
  double play=.001,detector=.001;
  for(int i=0;i<10000;++i) {
    double e=.001+.5*h*std::sin(i*.731);
    auto step=filtered_net_detector(.002,e,play,detector,.002);
    assert(step.play==play&&step.memory==.002);play=step.play;detector=step.detector;
  }
  const double nan=std::numeric_limits<double>::quiet_NaN(),inf=std::numeric_limits<double>::infinity();
  for(double bad:{nan,inf,-inf}) {
    rejects([&]{filtered_net_detector(bad,0.,0.,0.,.002);});
    rejects([&]{filtered_net_detector(0.,bad,0.,0.,.002);});
    rejects([&]{filtered_net_detector(0.,0.,bad,0.,.002);});
    rejects([&]{filtered_net_detector(0.,0.,0.,bad,.002);});
    rejects([&]{filtered_net_detector(0.,0.,0.,0.,bad);});
  }
  for(double bad:{0.,-.001,.02001})rejects([&]{filtered_net_detector(0.,0.,0.,0.,bad);});
  rejects([&]{filtered_net_detector(0.,std::numeric_limits<double>::max(),0.,-std::numeric_limits<double>::max(),.002);});
  size_t dc=0;
  for(int n=0;n<=3920;++n) {
    double k=20+n*.25;auto s=SpringResponse::selected_overrun_range(k),old=s;s.select_net_unloading_memory(true);s.select_filtered_net_detector(true);
    s.update(0.,0.,.02);old.update(0.,0.,.02);
    for(int i=1;i<=1800;++i) {assert(s.update(.001,i*.01,.02)==old.update(.001,i*.01,.02));}
    assert(std::abs(s.output()-.001)<1e-8);++dc;
  }
  size_t chatter=0;
  for(double k:{20.,100.,200.,500.,1000.})for(double mean:{-.001,0.,.001})for(bool alternating:{false,true}) {
    auto old=SpringResponse::selected_overrun_range(k),candidate=old;candidate.select_net_unloading_memory(true);candidate.select_filtered_net_detector(true);
    old.update(0.,0.,.02);candidate.update(0.,0.,.02);double sumold=0.,sumnew=0.;size_t count=0;
    for(int i=1;i<=20000;++i) {
      double noise=alternating ? (i%2 ? 1. : -1.) : .6*std::sin(i*.731)+.4*std::sin(i*.137);
      double error=mean+noise*h/2,a=old.update(error,i*.002,.02),b=candidate.update(error,i*.002,.02);
      assert(a==b);  // Same entire response, stronger than final mean alone.
      if(i>15000) {sumold+=k*a;sumnew+=k*b;++count;}
    }
    assert(sumold==sumnew);++chatter;
    if(mean==.001&&alternating)std::cout<<"RIPPLE "<<k<<' '<<sumold/count/mean<<' '<<sumnew/count/mean<<'\n';
  }
  auto s=SpringResponse::selected_overrun_range(1000.);s.select_net_unloading_memory(true);s.select_filtered_net_detector(true);auto mirror=s;
  s.update(0.,0.,.02);mirror.update(0.,0.,.02);
  for(int i=1;i<=20000;++i) {
    double e=.003*std::sin(i*.017)+.0001*std::cos(i*.071),t=i*.002;
    near(s.update(e,t,.02),-mirror.update(-e,t,.02));near(s.net_unloading_play(),-mirror.net_unloading_play());near(s.net_unloading_detector(),-mirror.net_unloading_detector());
  }
  auto saved=s;double t=*s.time();
  rejects([&]{s.update(nan,t+.002,.02);});rejects([&]{s.update(0.,t-.001,.02);});
  rejects([&]{s.update(0.,t+.021,.02);});rejects([&]{s.select_net_unloading_memory(false);});rejects([&]{s.select_filtered_net_detector(false);});
  near(s.filtered(),saved.filtered());near(s.input(),saved.input());near(s.output(),saved.output());
  near(s.net_unloading_play(),saved.net_unloading_play());near(s.net_unloading_detector(),saved.net_unloading_detector());assert(s.time()==saved.time());
  near(s.update(.5,t,.02),saved.output());near(s.net_unloading_play(),saved.net_unloading_play());near(s.net_unloading_detector(),saved.net_unloading_detector());
  s.reset();assert(s.net_unloading_memory_selected()&&!s.time()&&s.output()==0.&&s.net_unloading_play()==0.&&s.net_unloading_detector()==0.&&s.filtered_net_detector_selected());
  rejects([&]{s.select_net_unloading_memory(false);});
  s.select_filtered_net_detector(false);s.select_net_unloading_memory(false);
  rejects([&]{s.select_filtered_net_detector(true);});
  s.select_net_unloading_memory(true);s.select_filtered_net_detector(true);
  s.update(.003,1.,.02);assert(s.net_unloading_detector()==.003&&s.net_unloading_play()==.003);
  s.reset();s.update(0.,0.,.02);saved=s;
  rejects([&]{s.update(0.,.021,.03);});
  assert(s.time()==saved.time()&&s.net_unloading_detector()==saved.net_unloading_detector());
  assert(s.input()==saved.input()&&s.filtered()==saved.filtered()&&s.output()==saved.output()&&s.net_unloading_play()==saved.net_unloading_play());
  SpringResponse parallel(.025,.5,60.,.04);rejects([&]{parallel.select_net_unloading_memory(true);});rejects([&]{parallel.select_filtered_net_detector(true);});
  size_t recorded=0;
  if(argc==2) {
    auto response=SpringResponse::selected_overrun_range(1000.),old=response;response.select_net_unloading_memory(true);response.select_filtered_net_detector(true);
    std::ifstream input(argv[1]);assert(input);
    double time,e,z,p,d,spring,oldspring,oa,na,onA,nnA,ob,nb,onB,nnB;
    while(input>>time>>e>>z>>p>>d>>spring>>oldspring>>oa>>na>>onA>>nnA>>ob>>nb>>onB>>nnB) {
      if(!response.time()) {response.update(0.,time,.02);old.update(0.,time,.02);}
      double shaped=response.update(e,time,.02),before=old.update(e,time,.02);
      near(response.filtered(),z);near(response.net_unloading_play(),p);near(response.net_unloading_detector(),d);
      near(-.64*std::tanh(1000*shaped/.64),spring);near(-.64*std::tanh(1000*before/.64),oldspring);
      near(na-oa,spring-oldspring);near(nb-ob,oldspring-spring);
      near(onA+encoded_ff(na)-encoded_ff(oa),nnA);near(onB+encoded_ff(nb)-encoded_ff(ob),nnB);
      assert(std::abs(nnA)<.8&&std::abs(nnB)<.8);++recorded;
    }
    assert(input.eof()&&recorded==15505);
  } else assert(argc==1);
  std::cout<<laws<<" signed laws; "<<dc<<" constant DC shapes; "<<chatter
           <<" exact full chatter responses; 20000 mirror/state samples; "<<recorded<<" saved AB406 updates passed\n";
}
