#include "bounded_contact_release.hpp"
#include <cassert>
#include <limits>
int main() {
  using R=surface_research::BoundedContactRelease;
  for(auto source:{R::Source::Received,R::Source::Preview})for(double sign:{-1.,1.}) {
    R r;assert(!r.observe(100,100,sign*.499999,source));
    assert(r.observe(100,100,sign*.5,source));assert(r.event().tick==100);
    assert(r.event().estimate==sign*.5 && r.event().source==source);
    assert(!r.observe(101,100,sign*.7,source));assert(r.event().tick==100);
  }
  R r;assert(!r.observe(100,36,0.,R::Source::Received));
  for(int kind=0;kind<5;++kind) {
    bool rejected=false;
    try {r.observe(kind==0?99:101,kind==1?35:kind==2?102:100,
      kind==3?std::numeric_limits<double>::quiet_NaN():.6,
      kind==4?static_cast<R::Source>(3):R::Source::Preview);}
    catch(const std::invalid_argument&){rejected=true;}
    assert(rejected && r.event().tick<0);
  }
  assert(r.observe(101,101,-.6,R::Source::Preview));
}
