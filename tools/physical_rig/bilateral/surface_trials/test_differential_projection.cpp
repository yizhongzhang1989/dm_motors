#include "differential_projection.hpp"
#include "slow_local_velocity_damper.hpp"
#include <cassert>
#include <limits>
using surface_research::differential_projection;
using surface_research::SlowLocalVelocityDamper;
int main()
{
  for(int i=0;i<1000;++i) {
    const double a=.06*std::sin(.037*i),b=.06*std::cos(.059*i);
    const auto out=differential_projection({a,b});
    assert(out[0]==-out[1] && std::abs(out[0])<=.06);
    const double common=.5*a+.5*b;
    assert(std::abs(out[0]+common-a)<1e-16 && std::abs(out[1]+common-b)<1e-16);
    assert(differential_projection(out)==out);
    assert(differential_projection({a,a})[0]==0.);
    assert(differential_projection({a,-a})[0]==a);
  }
  SlowLocalVelocityDamper common,difference;
  assert(differential_projection(common.update(0.,.04,.04))[0]==0.);
  assert(differential_projection(difference.update(0.,.04,-.04))[0]==0.);
  double t=0.;
  for(int i=0;i<200;++i) {
    t+=i%2?.001:.003;
    assert(differential_projection(common.update(t,.04,.04))[0]==0.);
    const auto out=differential_projection(difference.update(t,.04,-.04));
    const double expected=-.06*std::tanh(.6*.04*(1.-std::exp(-t/.03))/.06);
    assert(std::abs(out[0]-expected)<1e-14 && out[1]==-out[0]);
  }
  for(double invalid:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    for(size_t axis=0;axis<2;++axis) {
      std::array<double,2> value{};value[axis]=invalid;bool caught=false;
      try {differential_projection(value);} catch(const std::invalid_argument &) {caught=true;}
      assert(caught);
    }
  }
  const auto huge=differential_projection({1e308,-1e308});assert(huge[0]==1e308 && huge[1]==-1e308);
}
