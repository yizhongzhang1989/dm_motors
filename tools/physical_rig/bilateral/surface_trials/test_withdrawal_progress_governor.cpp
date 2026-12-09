#include "withdrawal_progress_governor.hpp"
#include <cassert>
#include <iostream>
#include <random>
using G=surface_research::WithdrawalProgressGovernor;
constexpr int anchor=51444;
constexpr double clearance=.158,go=1000.;

G::Input input(int i,double q,int velocity=2047,double age=.001) {
  G::Input x;x.index=i;x.now=go+i/500.+.0002;x.epoch=123;
  x.frame_ns=static_cast<std::uint64_t>((x.now-age)*1e9);
  const int p=static_cast<int>(std::nearbyint((q+12.5)*65535/25));
  x.raw={0x13,static_cast<unsigned char>(p>>8),static_cast<unsigned char>(p),
    static_cast<unsigned char>(velocity>>4),static_cast<unsigned char>((velocity&15)<<4|7),255,25,25};
  return x;
}
double position(double progress) {
  const int c=anchor+static_cast<int>(std::nearbyint((-(clearance+.047)+progress)/G::bin));
  return (c+.5)*G::bin-12.5;
}
template<class F> void rejects(F f) {
  bool failed=false;try{f();}catch(const std::exception&){failed=true;}assert(failed);
}
double decoded_q(const G::Input& x) {return ((unsigned(x.raw[1])<<8)|x.raw[2])*25./65535.-12.5;}
double decoded_v(const G::Input& x) {return ((unsigned(x.raw[3])<<4)|(x.raw[4]>>4))*100./4095.-50.;}
long double corners(const G::Proposal& p,const G::Input& x,bool horizon=false) {
  long double worst=0,ep=static_cast<long double>(p.position)-decoded_q(x);
  long double ev=static_cast<long double>(p.velocity)-decoded_v(x);
  const long double up=25.L/65535+.5L*(horizon?p.planning_age:p.age),uv=100.L/4095;
  for(unsigned m=0;m<32;++m) {
    const long double kp=p.kp+((m&1)?1.L:-1.L)*500.L/4095;
    const long double kd=p.kd+((m&2)?1.L:-1.L)*5.L/4095;
    const long double torque=kp*(ep+((m&4)?up:-up))+kd*(ev+((m&8)?uv:-uv))+((m&16)?1.L:-1.L)*20.L/4095;
    worst=std::max(worst,std::abs(torque));
  }
  return worst;
}
int main() {
  for(auto a:std::array<std::pair<double,long>,8>{{{.5,0},{1.5,2},{2.5,2},{3.5,4},{-.5,0},{-1.5,-2},{-2.5,-2},{-3.5,-4}}})assert(G::even_round(a.first)==a.second);
  G free(anchor,clearance,123,go),seed=free;
  double previous=0;int lastcode=-1;unsigned samples=0;
  for(int i=7750;i<13000;++i) {
    const auto x=input(i,position(G::nominal(i/500.)),2048);
    const auto p=free.preview(x);assert(p.alpha==1.);
    assert(std::abs(p.progress-G::nominal(i/500.))<2e-14);
    assert(p.position==position(G::nominal(i/500.)));
    if(i>7750)assert(p.velocity==(p.progress-previous)/.002);
    assert(p.increment>=0 && p.velocity>=0 && p.velocity<=G::speed+1e-13);
    if(lastcode>=0)assert(p.position_code>=lastcode && p.position_code-lastcode<=1);
    assert(corners(p,x)<=p.bound && p.bound<=p.planning_bound && p.planning_bound<=.70);
    assert(corners(p,x,true)<=p.planning_bound);
    free.commit(x,p);previous=p.progress;lastcode=p.position_code;++samples;
    if(i==8750)seed=free;
  }
  rejects([&]{free.preview(input(13000,position(previous)));});
  free.withdraw();rejects([&]{free.preview(input(12999,position(previous)));});

  G transaction(anchor,clearance,123,go);
  auto x=input(7751,position(0.));auto a=transaction.preview(x),b=transaction.preview(x);
  assert(a.progress==b.progress && transaction.progress()==0 && transaction.revision()==0);
  auto forged=a;forged.velocity+=.001;
  rejects([&]{transaction.commit(x,forged);});assert(transaction.revision()==0);
  transaction.commit(x,a);assert(transaction.revision()==1);
  rejects([&]{transaction.commit(x,a);});
  auto next=input(7752,position(transaction.progress()));
  next.frame_ns=x.frame_ns;next.raw=x.raw;auto same=transaction.preview(next);assert(same.age<.006);
  auto changed=next;changed.raw[2]^=1;rejects([&]{transaction.preview(changed);});
  assert(transaction.revision()==1);transaction.commit(next,same);
  auto after=input(7753,position(transaction.progress()));
  for(int kind=0;kind<10;++kind) {
    auto z=after;
    if(kind==0)z.now=NAN;
    if(kind==1)z.epoch=124;
    if(kind==2)z.raw[0]=0x03;
    if(kind==3)z.raw[0]=0x12;
    if(kind==4)z.raw[6]=48;
    if(kind==5)z.frame_ns=static_cast<std::uint64_t>((z.now-.0061)*1e9);
    if(kind==6)z.frame_ns=static_cast<std::uint64_t>((z.now+.001)*1e9);
    if(kind==7)z.index=7751;
    if(kind==8)z=input(7756,position(transaction.progress()));
    if(kind==9){z.raw[3]=0;z.raw[4]=0;}
    rejects([&]{transaction.preview(z);});assert(transaction.revision()==2);
  }
  auto impossible=input(7753,position(transaction.progress())-.1);
  rejects([&]{transaction.preview(impossible);});assert(transaction.revision()==2);

  G abrupt=seed;
  rejects([&]{abrupt.preview(input(8751,position(G::nominal(17.502))-.038,2047,.0025));});
  G limited=seed;unsigned restricted=0;
  for(int i=8751;i<13000;++i) {
    const double lag=.038*std::clamp((i/500.-17.5)/.5,0.,1.);
    auto z=input(i,position(G::nominal(i/500.))-lag,2047,.0025);
    const auto p=limited.preview(z);restricted+=p.alpha<1.;
    assert(p.bound<=p.planning_bound && p.planning_bound<=.70 && corners(p,z)<=p.bound);
    assert(corners(p,z,true)<=p.planning_bound);
    assert(p.progress<=G::nominal(i/500.)+1e-14);
    assert(p.increment>=0 && p.increment<=p.nominal_increment+1e-15);
    assert(std::abs(p.velocity-p.increment/.002)<1e-14);
    limited.commit(z,p);
  }
  assert(restricted>0 && limited.progress()<G::nominal(25.998));

  // Independent dense feasible-alpha oracle includes both native-code regions.
  // Each test starts from the same valid seed: no continuation after rejection.
  std::mt19937_64 rng(1114);unsigned feasible=0,infeasible=0,dense_points=0,chronology=0;
  const auto seed_frame=input(8750,position(G::nominal(17.5)),2048).frame_ns;
  for(int n=0;n<3000;++n) {
    auto z=input(8751,position(G::nominal(17.502))+std::uniform_real_distribution<double>(-.05,.05)(rng),
      std::uniform_int_distribution<int>(2028,2067)(rng),std::uniform_real_distribution<double>(.00001,.0059)(rng));
    // A force-only oracle cannot authorize an older frame than the committed
    // seed. Keep those randomized cases as explicit chronology rejections.
    if(z.frame_ns<seed_frame){rejects([&]{seed.preview(z);});++chronology;continue;}
    const double dt=.002,available=G::nominal(17.502)-G::nominal(17.5);
    double best=-1;
    for(int k=0;k<=1000;++k) {
      const double alpha=k/1000.,progress=seed.progress()+alpha*available;
      const double v=(progress-seed.progress())/dt;
      const double bound=surface_research::static_loading_bound(position(progress),v,123.5*500/4095,1638.5*5/4095,0.,decoded_q(z),decoded_v(z),std::nextafter(.006,0.));
      if(bound<=.70)best=alpha;
      ++dense_points;
    }
    try {
      const auto p=seed.preview(z);assert(p.alpha+1e-12>=best && p.bound<=p.planning_bound && p.planning_bound<=.70 && corners(p,z)<=p.bound && corners(p,z,true)<=p.planning_bound);
      assert(p.progress>=seed.progress() && p.progress<=G::nominal(17.502)+1e-14);++feasible;
    }catch(const std::invalid_argument& error) {if(best>=0)std::cerr<<"ORACLE_CASE "<<n<<" age "<<(z.now-z.frame_ns*1e-9)<<" reason "<<error.what()<<"\n";assert(best<0);++infeasible;}
  }
  assert(feasible>0 && infeasible>0);
  std::cout<<"{\"passed\":true,\"nominal_samples\":"<<samples<<",\"restricted_samples\":"<<restricted
    <<",\"random_cases\":3000,\"chronology_rejections\":"<<chronology
    <<",\"dense_oracle_cases\":"<<(3000-chronology)<<",\"dense_points\":"<<dense_points<<",\"feasible\":"<<feasible
    <<",\"infeasible\":"<<infeasible<<",\"limited_end_progress\":"<<limited.progress()<<"}\n";
}
