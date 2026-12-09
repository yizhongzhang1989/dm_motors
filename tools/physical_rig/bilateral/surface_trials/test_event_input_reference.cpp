#include "event_input_reference.hpp"
#include <iostream>
#include <iomanip>
#include <functional>
#include <string>
#include <vector>

using K=surface_research::EventInputReference;
constexpr std::uint64_t go=100000000000ULL;
K::Binding binding() {return {go,17,54070,.26718726172879315,6.052381992340088,
                            K::upper-.26718726172879315};}
double expected_seek(double t,double gap) {
  const double v=(gap+.04)/7.;
  if(t<=1)return 0;
  if(t<2)return -v*(t-1-std::sin(K::pi*(t-1))/K::pi)/2.;
  if(t<=8)return -v*(t-1.5);
  if(t<9)return -v*(6.5+(t-8)/2.+std::sin(K::pi*(t-8))/(2*K::pi));
  return -gap-.04;
}
K::Input input(int i,double delta,K::Phase phase=K::Phase::Seek,std::uint64_t seq=0) {
  auto b=binding();K::Input x{};
  x.index=i;x.now_ns=go+std::uint64_t(i)*2000000ULL;x.frame_ns=x.now_ns-1000000ULL;
  x.epoch=b.epoch;x.event_sequence=seq;x.phase=phase;
  const int code=b.anchor+static_cast<int>(K::even_round(delta/K::bin));
  x.raw={0x13,static_cast<unsigned char>(code>>8),static_cast<unsigned char>(code&255),
         0x7f,0xf7,0xff,30,30};
  return x;
}
int main(int argc,char** argv) {
  try {
    unsigned checks=0;
    const auto require=[&](bool ok){++checks;if(!ok)throw std::runtime_error("check "+std::to_string(checks));};
    const auto reject=[&](const std::function<void()>& f){bool caught=false;try{f();}
      catch(const std::exception&){caught=true;}require(caught);};
    if(argc==2 && std::string(argv[1])=="--receipts") {
      K k(binding());const double frozen=expected_seek(4399/500.,binding().clearance);
      std::cout<<std::setprecision(17)<<"index,phase,event_sequence,frame_ns,position_code,delta,frozen,transition,bound,revision\n";
      for(int i=0;i<13000;++i) {
        const auto phase=i<4400?K::Phase::Seek:i<7150?K::Phase::Hold:K::Phase::Withdraw;
        const double t=(i-7150)/500.;
        const double delta=i<4400?expected_seek(i/500.,binding().clearance):i<7150?frozen:
          frozen+K::withdrawal_speed*(t<1?(t-std::sin(K::pi*t)/K::pi)/2:t-.5);
        const auto in=input(i,delta,phase,i<4400?0:i<7150?1:2);
        const auto p=k.preview(in);k.commit(in,p);
        std::cout<<i<<','<<int(p.phase)<<','<<p.event_sequence<<','<<in.frame_ns<<','<<p.code<<','
          <<p.displacement<<','<<p.frozen<<','<<p.transition_index<<','<<p.bound<<','<<p.revision<<'\n';
      }
      return 0;
    }
    reject([&]{auto b=binding();b.epoch=0;K x(b);});
    reject([&]{auto b=binding();b.origin_b+=.001;K x(b);});
    reject([&]{auto b=binding();b.clearance=.36;K x(b);});
    reject([&]{auto b=binding();b.origin_a=12.4;K x(b);});
    K k(binding());const auto a=input(0,0);auto p=k.preview(a);require(k.revision()==0);
    auto bad=p;bad.position+=K::bin;reject([&]{k.commit(a,bad);});require(k.revision()==0);
    k.commit(a,p);require(k.revision()==1);reject([&]{k.commit(a,p);});
    for(int kind=0;kind<10;++kind) {
      auto x=input(1,0);
      if(kind==0)x.epoch=18;
      if(kind==1)x.frame_ns=x.now_ns+1;
      if(kind==2)x.frame_ns=x.now_ns-6000000;
      if(kind==3)x.raw[0]=0x03;
      if(kind==4)x.raw[6]=48;
      if(kind==5)x.phase=K::Phase::Withdraw;
      if(kind==6)x.event_sequence=1;
      if(kind==7)x.index=4;
      if(kind==8)x.raw[1]=0;
      if(kind==9)x.now_ns+=6000000;
      reject([&]{(void)k.preview(x);});
      require(k.revision()==1);
    }
    auto h=input(1,0,K::Phase::Hold,1);p=k.preview(h);k.commit(h,p);
    auto early=input(2,0,K::Phase::Withdraw,2);reject([&]{(void)k.preview(early);});
    for(int i=2;i<=2750;++i){auto in=input(i,0,K::Phase::Hold,1);p=k.preview(in);k.commit(in,p);}
    auto leave=input(2751,0,K::Phase::Withdraw,2);p=k.preview(leave);require(p.displacement==0.);k.commit(leave,p);
    auto revert=input(2752,0,K::Phase::Hold,3);reject([&]{(void)k.preview(revert);});
    k.terminate();reject([&]{(void)k.preview(input(2752,0,K::Phase::Withdraw,2));});
    K seek(binding());
    for(int i=0;i<5000;++i){auto in=input(i,expected_seek(i/500.,binding().clearance));p=seek.preview(in);seek.commit(in,p);}
    reject([&]{(void)seek.preview(input(5000,expected_seek(10.,binding().clearance)));});
    auto late=input(5000,expected_seek(10.,binding().clearance),K::Phase::Hold,1);
    reject([&]{(void)seek.preview(late);});
    require(K::even_round(.5)==0 && K::even_round(1.5)==2 && K::even_round(-.5)==0 && K::even_round(-1.5)==-2);
    std::cout<<checks<<" checks passed; no motor IO, no hardware admission\n";
    return 0;
  } catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
