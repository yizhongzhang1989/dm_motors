#include "known_surface_model.hpp"
#include <cassert>
#include <limits>
int main() {
  using surface_research::KnownSurfaceModel;
  for(int side:{-1,1})for(double k:{200.,20000.}) {
    auto c=YAML::Load("initial_position_b: -334.190185546875\nknown_surface_transition_model: {name: offline_known_surface_transition_v1, initial_clearance: 0.06, side: 1, wall_stiffness: 200}");
    c["known_surface_transition_model"]["side"]=side;
    c["known_surface_transition_model"]["wall_stiffness"]=k;
    const auto s=KnownSurfaceModel::read(c);
    const double face=side<0?s.lower:s.upper;
    assert(s.enabled && s.wall(face,0).torque()==0.);
    assert(s.wall(face-side*.001,0.).torque()==0.);
    auto w=s.wall(face+side*.001,side*.02);
    const double p=std::max(-w.lower_penetration,w.upper_penetration);
    assert(std::abs(w.torque()+side*(k*p+.04))<1e-10);
    assert(std::abs(w.energy-.5*k*p*p)<1e-12);
    assert(s.wall(face+side*.001,-side*20.).torque()==0.);
    bool rejected=false;try{s.wall(std::numeric_limits<double>::quiet_NaN(),0.);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
    c["known_surface_transition_model"]["initial_clearance"]=.09;
    rejected=false;try{KnownSurfaceModel::read(c);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
  }
  assert(!KnownSurfaceModel::read(YAML::Load("{}" )).enabled);
}
