#include <dm_motor_bilateral_control/spring_response.hpp>
#include <dm_motor_bilateral_control/unloading_distance_memory.hpp>
#include <cassert>
#include <fstream>
#include <iostream>
#include <limits>
using namespace dm_motor_bilateral_control;
using surface_research::unloading_distance_memory;
void near(double a,double b) {assert(std::abs(a-b)<1e-11);}
template<class F> void rejects(F f) {
  bool bad=false;try {f();}catch(const std::exception&) {bad=true;}assert(bad);
}
double encoded_ff(double value) {
  dm_motor::Mapping map;
  return dm_motor::decode_mit(dm_motor::mit_frame(1,{0.,0.,0.,0.,value},map),map).t;
}
int main(int argc,char **argv) {
  constexpr double distance=50./65535.;size_t laws=0;
  for(double state:{-.003,-.0002,0.,.0002,.003})
  for(double old:{-.005,0.,.005})for(double delta:{-4*distance,-distance,0.,distance,4*distance}) {
    double e=old+delta,result=unloading_distance_memory(state,e,old);
    assert(std::abs(result)<=std::abs(state));near(result,-unloading_distance_memory(-state,-e,-old));
    if(state*delta>=0)near(result,state);
    else near(result,state*std::exp(-std::abs(delta)/distance));
    ++laws;
  }
  const double nan=std::numeric_limits<double>::quiet_NaN(),inf=std::numeric_limits<double>::infinity();
  for(double bad:{nan,inf,-inf}) {
    rejects([&]{unloading_distance_memory(bad,0.,0.);});
    rejects([&]{unloading_distance_memory(0.,bad,0.);});
    rejects([&]{unloading_distance_memory(0.,0.,bad);});
  }
  rejects([&]{unloading_distance_memory(0.,std::numeric_limits<double>::max(),-std::numeric_limits<double>::max());});
  size_t dc=0;
  for(int n=0;n<=3920;++n) {
    double k=20+n*.25;auto s=SpringResponse::selected_overrun_range(k);
    auto old=SpringResponse::selected_overrun_range(k);s.select_unloading_distance_memory(true);
    assert(s.unloading_distance_memory_selected());s.update(0.,0.,.02);old.update(0.,0.,.02);
    for(int i=1;i<=1800;++i) {
      double a=s.update(.001,i*.01,.02),b=old.update(.001,i*.01,.02);
      assert(a==b);  // Constant displacement: no forgetting, exact old DC buildup.
    }
    assert(std::abs(s.output()-.001)<1e-8);++dc;
  }
  auto s=SpringResponse::selected_overrun_range(1000.);s.select_unloading_distance_memory(true);
  auto mirror=s;s.update(0.,0.,.02);mirror.update(0.,0.,.02);
  for(int i=1;i<=20000;++i) {
    double e=.003*std::sin(i*.017)+.0001*std::cos(i*.071),t=i*.002;
    near(s.update(e,t,.02),-mirror.update(-e,t,.02));
  }
  auto state=s;double t=*s.time();
  rejects([&]{s.update(nan,t+.002,.02);});
  rejects([&]{s.update(0.,t-.001,.02);});
  rejects([&]{s.update(0.,t+.021,.02);});
  rejects([&]{s.select_unloading_distance_memory(false);});
  near(s.filtered(),state.filtered());near(s.input(),state.input());near(s.output(),state.output());assert(s.time()==state.time());
  near(s.update(.5,t,.02),state.output());  // Repeated timestamp cannot change memory.
  s.reset();assert(s.unloading_distance_memory_selected()&&!s.time()&&s.output()==0.);
  SpringResponse parallel(.025,.5,60.,.04);rejects([&]{parallel.select_unloading_distance_memory(true);});
  // Sensitivity result, not a usability pass: constant mean gap with one-bin
  // quantization chatter must be distinguished from the exact constant input.
  for(double k:{20.,100.,200.,500.,1000.}) {
    auto old=SpringResponse::selected_overrun_range(k),candidate=old;
    candidate.select_unloading_distance_memory(true);old.update(0.,0.,.02);candidate.update(0.,0.,.02);
    double sum_old=0.,sum_new=0.,force_old=0.,force_new=0.;size_t count=0;
    for(int i=1;i<=20000;++i) {
      double error=.001+(i%2 ? 1. : -1.)*25./65535./2.;
      double a=old.update(error,i*.002,.02),b=candidate.update(error,i*.002,.02);
      if(i>15000) {sum_old+=k*a;sum_new+=k*b;force_old+=.64*std::tanh(k*a/.64);
        force_new+=.64*std::tanh(k*b/.64);++count;}
    }
    std::cout<<"RIPPLE "<<k<<' '<<sum_old/count/.001<<' '<<sum_new/count/.001<<' '
             <<force_old/count<<' '<<force_new/count<<'\n';
  }
  size_t recorded=0;
  if(argc==2) {
    auto response=SpringResponse::selected_overrun_range(1000.);response.select_unloading_distance_memory(true);
    std::ifstream input(argv[1]);assert(input);
    double time,e,z,spring,oa,na,onA,nnA,ob,nb,onB,nnB;
    while(input>>time>>e>>z>>spring>>oa>>na>>onA>>nnA>>ob>>nb>>onB>>nnB) {
      if(!response.time())response.update(0.,time,.02);
      double shaped=response.update(e,time,.02);near(response.filtered(),z);
      near(-.64*std::tanh(1000*shaped/.64),spring);
      near(onA+encoded_ff(na)-encoded_ff(oa),nnA);
      near(onB+encoded_ff(nb)-encoded_ff(ob),nnB);
      assert(std::abs(nnA)<.8&&std::abs(nnB)<.8);++recorded;
    }
    assert(input.eof()&&recorded==15505);
  } else assert(argc==1);
  std::cout<<laws<<" signed laws; "<<dc<<" exact constant-error DC shapes; 20000 mirror/state samples; "
           <<recorded<<" saved AB406 memory/codec updates passed\n";
}
