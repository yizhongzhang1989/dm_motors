#ifndef SIGNED_GUARD_HEADER
#define SIGNED_GUARD_HEADER "signed_static_loading_guard.hpp"
#endif
#include SIGNED_GUARD_HEADER
#include <algorithm>
#include <array>
#include <cassert>
#include <iostream>
#include <random>

using Input=std::array<double,8>;
double estimate(const Input& x) {
  return surface_research::static_loading_bound(x[0],x[1],x[2],x[3],x[4],x[5],x[6],x[7]);
}
bool admitted(const Input& x) {
  try {surface_research::admit_static_loading(x[0],x[1],x[2],x[3],x[4],x[5],x[6],x[7]);return true;}
  catch(const std::runtime_error&) {return false;}
}
// Independent multi-affine corner enumeration, not the implementation formula.
long double corners(const Input& x) {
  long double worst=0;
  const long double ep=static_cast<long double>(x[0])-x[5];
  const long double ev=static_cast<long double>(x[1])-x[6];
  const long double up=25.L/65535+.5L*x[7],uv=100.L/4095;
  for(unsigned mask=0;mask<32;++mask) {
    const long double kp=std::clamp(x[2]+((mask&1)?1.L:-1.L)*500.L/4095,0.L,500.L);
    const long double kd=std::clamp(x[3]+((mask&2)?1.L:-1.L)*5.L/4095,0.L,5.L);
    const long double e=ep+((mask&4)?up:-up),w=ev+((mask&8)?uv:-uv);
    const long double f=x[4]+((mask&16)?1.L:-1.L)*20.L/4095;
    worst=std::max(worst,std::abs(kp*e+kd*w+f));
  }
  return worst;
}
long double wire(double x,long double lo,long double hi,unsigned maximum) {
  const auto code=static_cast<unsigned>((x-static_cast<double>(lo))*maximum/static_cast<double>(hi-lo));
  return lo+static_cast<long double>(code)*(hi-lo)/maximum;
}
int main() {
  std::mt19937_64 rng(472);
  auto draw=[&](double lo,double hi){return std::uniform_real_distribution<double>(lo,hi)(rng);};
  unsigned boxes=0,codecs=0;
  for(unsigned i=0;i<25000;++i) {
    Input x{draw(-12.5,12.5),draw(-50,50),draw(0,500),draw(0,5),draw(-10,10),
            draw(-12.5,12.5),draw(-.5,.5),draw(0,.006)};
    const auto b=estimate(x);assert(static_cast<long double>(b)>=corners(x));++boxes;
    for(double drift:{-1.,1.}) {
      const long double torque=wire(x[2],0,500,4095)*(wire(x[0],-12.5,12.5,65535)-(x[5]+drift*.5L*x[7]))+
        wire(x[3],0,5,4095)*(wire(x[1],-50,50,4095)-x[6])+wire(x[4],-10,10,4095);
      assert(std::abs(torque)<=b);++codecs;
    }
  }
  const Input valid{0.,0.,10.,2.,0.,0.,0.,.002};
  for(unsigned field=0;field<8;++field)for(double value:{NAN,INFINITY,-INFINITY}) {
    auto x=valid;x[field]=value;assert(!admitted(x));
  }
  for(auto pair:std::array<std::pair<unsigned,double>,16>{{{0,12.50001},{0,-12.50001},{1,50.0001},{1,-50.0001},
      {2,-.001},{2,500.001},{3,-.001},{3,5.001},{4,10.001},{4,-10.001},{5,12.50001},{5,-12.50001},
      {6,.50001},{6,-.50001},{7,-.001},{7,.006}}}) {
    auto x=valid;x[pair.first]=pair.second;assert(!admitted(x));
  }
  Input opposed{-.03567,0.,82.5*500/4095.,1638.5*5/4095.,0.,0.,-.1587301587,.000633};
  assert(admitted(opposed));assert(estimate(opposed)>.10&&estimate(opposed)<.12);
  auto reinforcing=opposed;reinforcing[6]*=-1;assert(!admitted(reinforcing));
  auto held=opposed;held[0]=-.08;held[6]=0.;assert(!admitted(held));
  // Search both sides of the real gate with the implementation's outward
  // rounding. A returned bound above .70 must always reject.
  Input boundary=valid;boundary[2]=boundary[3]=0.;
  double lo=.60,hi=.75;
  for(unsigned i=0;i<64;++i) {boundary[4]=(lo+hi)/2;if(admitted(boundary))lo=boundary[4];else hi=boundary[4];}
  boundary[4]=lo;assert(admitted(boundary)&&estimate(boundary)<=.70);
  boundary[4]=hi;assert(!admitted(boundary)&&estimate(boundary)>.70);
  for(double q:{-12.5,0.,12.5})for(double kp:{0.,500.})for(double kd:{0.,5.}) {
    Input x{q,0.,kp,kd,0.,q,0.,std::nextafter(.006,0.)};
    assert(static_cast<long double>(estimate(x))>=corners(x));++boxes;
  }
  std::cout<<"boxes="<<boxes<<" corners="<<boxes*32<<" codec_cases="<<codecs
    <<"; invalid inputs, opposing/reinforcing forces, held load and .70 boundary passed\n";
}
